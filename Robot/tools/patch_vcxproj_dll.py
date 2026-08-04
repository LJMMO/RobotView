import re
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(r"E:\Robot\Robot")
EXPORT_DEFINES = {
    "RobotBackend": "ROBOTBACKEND_EXPORTS",
    "RobotFrontendBase": "ROBOTFRONTENDBASE_EXPORTS",
    "RobotCameraCalibration": "ROBOTCAMERACALIBRATION_EXPORTS",
    "RobotOCC": "ROBOTOCC_EXPORTS",
    "RobotKinematics": "ROBOTKINEMATICS_EXPORTS",
    "RobotHandEyeCalibration": "ROBOTHANDEYECALIBRATION_EXPORTS",
    "RobotModelViewer": "ROBOTMODELVIEWER_EXPORTS",
    "RobotDeviceLibrary": "ROBOTDEVICELIBRARY_EXPORTS",
}

DLL_MAIN = r"..\RobotBackend\src\RobotDllMain.cpp"
NS = {"ms": "http://schemas.microsoft.com/developer/msbuild/2003"}
ET.register_namespace("", NS["ms"])


def patch_vcxproj(path: Path, export_define: str) -> None:
    text = path.read_text(encoding="utf-8")
    text = text.replace("<ConfigurationType>StaticLibrary</ConfigurationType>", "<ConfigurationType>DynamicLibrary</ConfigurationType>")

    if "RobotDll.props" not in text:
        text = text.replace(
            '<Import Project="$(RobotSdkRoot)RobotBin.props" />',
            '<Import Project="$(RobotSdkRoot)RobotBin.props" />\n    <Import Project="$(RobotSdkRoot)RobotDll.props" />',
        )

    if "RobotDllExportDefine" not in text:
        insert = f'''  <PropertyGroup>
    <RobotDllExportDefine>{export_define}</RobotDllExportDefine>
  </PropertyGroup>
'''
        text = text.replace("  <Import Project=\"$(VCTargetsPath)\\Microsoft.Cpp.props\" />", insert + "  <Import Project=\"$(VCTargetsPath)\\Microsoft.Cpp.props\" />")

    if "RobotDllMain.cpp" not in text:
        text = text.replace(
            "  <ItemGroup>\n    <ClCompile Include=",
            f"  <ItemGroup>\n    <ClCompile Include=\"{DLL_MAIN}\" />\n    <ClCompile Include=",
            1,
        )

    path.write_text(text, encoding="utf-8", newline="\r\n")
    print(f"patched {path.name}")


for name, define in EXPORT_DEFINES.items():
    patch_vcxproj(ROOT / name / f"{name}.vcxproj", define)

# RobotView stays Application; add ROBOT_SHARED_LIBS for dllimport
view_path = ROOT / "RobotView" / "RobotView.vcxproj"
view_text = view_path.read_text(encoding="utf-8")
if "ROBOT_SHARED_LIBS" not in view_text:
    view_text = view_text.replace(
        "SPDLOG_HEADER_ONLY;FMT_UNICODE=0;%(PreprocessorDefinitions)",
        "SPDLOG_HEADER_ONLY;FMT_UNICODE=0;ROBOT_SHARED_LIBS;%(PreprocessorDefinitions)",
    )
    view_path.write_text(view_text, encoding="utf-8", newline="\r\n")
    print("patched RobotView.vcxproj")

print("done")
