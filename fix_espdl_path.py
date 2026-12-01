# PlatformIO gives esp-dl a relative build dir, so its embed step writes the
# face model one folder too deep. Pack the model here and compile that file
# from src/CMakeLists.txt instead.
Import("env")

import subprocess
from pathlib import Path

root = Path(".")
utilities = root / "managed_components/espressif__esp-dl/fbs_loader/cmake/utilities.cmake"
text = utilities.read_text(encoding="utf-8") if utilities.exists() else ""
needle = "    idf_build_get_property(build_dir BUILD_DIR)\n"
fix = (
    needle
    + "    idf_build_get_property(project_dir PROJECT_DIR)\n"
    + '    if(NOT IS_ABSOLUTE "${build_dir}")\n'
    + '        set(build_dir "${project_dir}/${build_dir}")\n'
    + "    endif()\n"
)
if 'if(NOT IS_ABSOLUTE "${build_dir}")' not in text and needle in text:
    utilities.write_text(text.replace(needle, fix, 1), encoding="utf-8")

component = root / "managed_components/espressif__human_face_detect/CMakeLists.txt"
component_text = component.read_text(encoding="utf-8")
broken = """    if(CONFIG_HUMAN_FACE_DETECT_MODEL_IN_FLASH_RODATA)
        target_add_aligned_binary_data(${COMPONENT_LIB} ${packed_model} BINARY)
    endif()
"""
kept = """    # Embedded by the project. PlatformIO doubles this helper's output path.
    if(FALSE)
        target_add_aligned_binary_data(${COMPONENT_LIB} ${packed_model} BINARY)
    endif()
"""
if broken in component_text:
    component.write_text(component_text.replace(broken, kept, 1), encoding="utf-8")

build = root / ".pio/build/xiao"
models = root / "managed_components/espressif__human_face_detect/models/s3"
packed = build / "espdl_models/human_face_detect.espdl"
assembly = build / "human_face_detect.espdl.S"
sources = [
    models / "human_face_detect_msr_s8_v1.espdl",
    models / "human_face_detect_mnp_s8_v1.espdl",
]
if all(path.exists() for path in sources):
    stale = not packed.exists() or not assembly.exists()
    if not stale:
        newest = max(path.stat().st_mtime for path in sources)
        stale = packed.stat().st_mtime < newest or assembly.stat().st_mtime < packed.stat().st_mtime
    if stale:
        packed.parent.mkdir(parents=True, exist_ok=True)
        python = Path(r"C:\Users\domin\AppData\Local\Programs\Python\Python313\python.exe")
        subprocess.check_call(
            [
                str(python),
                str(root / "managed_components/espressif__esp-dl/fbs_loader/pack_espdl_models.py"),
                "--model_path",
                str(sources[0]),
                str(sources[1]),
                "--out_file",
                str(packed),
            ]
        )
        cmake = Path(r"C:\Users\domin\.platformio\packages\tool-cmake\bin\cmake.exe")
        subprocess.check_call(
            [
                str(cmake),
                f"-DDATA_FILE={packed.as_posix()}",
                f"-DSOURCE_FILE={assembly.as_posix()}",
                "-DFILE_TYPE=BINARY",
                "-P",
                str(root / "managed_components/espressif__esp-dl/fbs_loader/cmake/data_file_embed_asm_aligned.cmake"),
            ]
        )

# Persoonsdetectie: zelfde pad-fout, zelfde oplossing als het gezichtsmodel.
component = root / "managed_components/espressif__pedestrian_detect/CMakeLists.txt"
if component.exists():
    component_text = component.read_text(encoding="utf-8")
    broken = """    if(CONFIG_PEDESTRIAN_DETECT_MODEL_IN_FLASH_RODATA)
        target_add_aligned_binary_data(${COMPONENT_LIB} ${packed_model} BINARY)
    endif()
"""
    kept = """    # Embedded by the project. PlatformIO doubles this helper's output path.
    if(FALSE)
        target_add_aligned_binary_data(${COMPONENT_LIB} ${packed_model} BINARY)
    endif()
"""
    if broken in component_text:
        component.write_text(component_text.replace(broken, kept, 1), encoding="utf-8")

    model = root / "managed_components/espressif__pedestrian_detect/models/s3/pedestrian_detect_pico_s8_v1.espdl"
    packed = build / "espdl_models/pedestrian_detect.espdl"
    assembly = build / "pedestrian_detect.espdl.S"
    if model.exists() and (not assembly.exists() or assembly.stat().st_mtime < model.stat().st_mtime):
        packed.parent.mkdir(parents=True, exist_ok=True)
        python = Path(r"C:\Users\domin\AppData\Local\Programs\Python\Python313\python.exe")
        subprocess.check_call(
            [
                str(python),
                str(root / "managed_components/espressif__esp-dl/fbs_loader/pack_espdl_models.py"),
                "--model_path",
                str(model),
                "--out_file",
                str(packed),
            ]
        )
        cmake = Path(r"C:\Users\domin\.platformio\packages\tool-cmake\bin\cmake.exe")
        subprocess.check_call(
            [
                str(cmake),
                f"-DDATA_FILE={packed.as_posix()}",
                f"-DSOURCE_FILE={assembly.as_posix()}",
                "-DFILE_TYPE=BINARY",
                "-P",
                str(root / "managed_components/espressif__esp-dl/fbs_loader/cmake/data_file_embed_asm_aligned.cmake"),
            ]
        )


# Gsm herkennen: COCO-model (yolo11n 320), zelfde oplossing.
component = root / "managed_components/espressif__coco_detect/CMakeLists.txt"
if component.exists():
    component_text = component.read_text(encoding="utf-8")
    broken = """    if(CONFIG_COCO_DETECT_MODEL_IN_FLASH_RODATA)
        target_add_aligned_binary_data(${COMPONENT_LIB} ${packed_model} BINARY)
    endif()
"""
    kept = """    # Embedded by the project. PlatformIO doubles this helper's output path.
    if(FALSE)
        target_add_aligned_binary_data(${COMPONENT_LIB} ${packed_model} BINARY)
    endif()
"""
    if broken in component_text:
        component.write_text(component_text.replace(broken, kept, 1), encoding="utf-8")

    model = root / "managed_components/espressif__coco_detect/models/s3/coco_detect_yolo11n_320_s8_v3.espdl"
    packed = build / "espdl_models/coco_detect.espdl"
    assembly = build / "coco_detect.espdl.S"
    if model.exists() and (not assembly.exists() or assembly.stat().st_mtime < model.stat().st_mtime):
        packed.parent.mkdir(parents=True, exist_ok=True)
        python = Path(r"C:\Users\domin\AppData\Local\Programs\Python\Python313\python.exe")
        subprocess.check_call(
            [
                str(python),
                str(root / "managed_components/espressif__esp-dl/fbs_loader/pack_espdl_models.py"),
                "--model_path",
                str(model),
                "--out_file",
                str(packed),
            ]
        )
        cmake = Path(r"C:\Users\domin\.platformio\packages\tool-cmake\bin\cmake.exe")
        subprocess.check_call(
            [
                str(cmake),
                f"-DDATA_FILE={packed.as_posix()}",
                f"-DSOURCE_FILE={assembly.as_posix()}",
                "-DFILE_TYPE=BINARY",
                "-P",
                str(root / "managed_components/espressif__esp-dl/fbs_loader/cmake/data_file_embed_asm_aligned.cmake"),
            ]
        )


# Gezichtsherkenning (zelfde persoon of iemand anders): MFN-model, zelfde oplossing.
component = root / "managed_components/espressif__human_face_recognition/CMakeLists.txt"
if component.exists():
    component_text = component.read_text(encoding="utf-8")
    broken = """    if(CONFIG_HUMAN_FACE_FEAT_MODEL_IN_FLASH_RODATA)
        target_add_aligned_binary_data(${COMPONENT_LIB} ${packed_model} BINARY)
    endif()
"""
    kept = """    # Embedded by the project. PlatformIO doubles this helper's output path.
    if(FALSE)
        target_add_aligned_binary_data(${COMPONENT_LIB} ${packed_model} BINARY)
    endif()
"""
    if broken in component_text:
        component.write_text(component_text.replace(broken, kept, 1), encoding="utf-8")

    model = root / "managed_components/espressif__human_face_recognition/models/s3/human_face_feat_mfn_s8_v1.espdl"
    packed = build / "espdl_models/human_face_feat.espdl"
    assembly = build / "human_face_feat.espdl.S"
    if model.exists() and (not assembly.exists() or assembly.stat().st_mtime < model.stat().st_mtime):
        packed.parent.mkdir(parents=True, exist_ok=True)
        python = Path(r"C:\Users\domin\AppData\Local\Programs\Python\Python313\python.exe")
        subprocess.check_call(
            [
                str(python),
                str(root / "managed_components/espressif__esp-dl/fbs_loader/pack_espdl_models.py"),
                "--model_path",
                str(model),
                "--out_file",
                str(packed),
            ]
        )
        cmake = Path(r"C:\Users\domin\.platformio\packages\tool-cmake\bin\cmake.exe")
        subprocess.check_call(
            [
                str(cmake),
                f"-DDATA_FILE={packed.as_posix()}",
                f"-DSOURCE_FILE={assembly.as_posix()}",
                "-DFILE_TYPE=BINARY",
                "-P",
                str(root / "managed_components/espressif__esp-dl/fbs_loader/cmake/data_file_embed_asm_aligned.cmake"),
            ]
        )
