"""Check both uVision source lists and compile their C sources with ARM GCC."""
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

MDK = Path(__file__).resolve().parents[1] / "MDK-ARM"
USB = {"usbd_core.c", "usb_dc_dwc2.c", "usb_glue_st.c"}
PROJECT = ET.parse(MDK / "PCAN_STM32H745I.uvprojx")


def check(core, out):
    target = PROJECT.find(f"./Targets/Target[TargetName='PCAN_STM32H745I_{core}']")
    settings = target.find("TargetOption/TargetArmAds/Cads/VariousControls")
    defines = settings.findtext("Define").replace(",", " ").split()
    paths = settings.findtext("IncludePath").replace("\\", "/").split(";")
    flags = [f"-D{d}" for d in defines] + [f"-I{p}" for p in paths if p]
    groups = target.findall("Groups/Group")
    cherry = [g for g in groups if g.findtext("GroupName") == "Middlewares/CherryUSB"]
    # uVision shares the groups across targets. Absence is not an exclusion.
    assert len(cherry) == 1, f"{core} must explicitly list the CherryUSB group"
    enabled = "GroupOption/CommonProperty/IncludeInBuild"
    assert cherry[0].findtext(enabled, "1") == ("0" if core == "CM4" else "1")
    assert {f.text for f in cherry[0].findall("Files/File/FileName")} == USB

    sources = []
    for group in groups:
        for f in group.findall("Files/File"):
            if f.findtext("FileOption/CommonProperty/IncludeInBuild",
                          group.findtext(enabled, "1")) == "0":
                continue
            path = Path(f.findtext("FilePath").replace("\\", "/"))
            assert (MDK / path).is_file(), path
            if path.suffix == ".c":
                sources.append(path)
    objects = [p.name for p in sources]
    assert objects and len(objects) == len(set(objects)), objects
    assert set(objects) & USB == (USB if core == "CM7" else set())
    assert ("pcan_usb_device.c" in objects) == (core == "CM7")
    for src in sources:
        subprocess.run(["arm-none-eabi-gcc", "-std=gnu11", "-mthumb",
                        f"-mcpu=cortex-m{core[-1]}", *flags, "-c", str(src),
                        "-o", str(out / (src.stem + ".o"))], cwd=MDK, check=True)
    print(f"{core}: compiled {len(sources)} C files, {len(set(objects) & USB)} CherryUSB")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        for cpu in ("CM4", "CM7"):
            check(cpu, Path(tmp))
