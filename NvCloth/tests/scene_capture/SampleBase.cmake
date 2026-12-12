# Compile the same scene translation units that register factories in the interactive sample.
set(sample_root "${NVCLOTH_DIR}/samples/SampleBase")
set(adapter "${CMAKE_CURRENT_SOURCE_DIR}/sample_base")
file(GLOB sample_scenes CONFIGURE_DEPENDS "${sample_root}/scene/scenes/*.cpp")
target_sources(scene_capture_test PRIVATE
    ${sample_scenes}
    "${sample_root}/scene/Scene.cpp"
    "${sample_root}/utils/ClothMeshGenerator.cpp"
    "${sample_root}/utils/JobManager.cpp"
    "${sample_root}/utils/MeshGenerator.cpp"
    SampleBaseReplay.cpp)
target_include_directories(scene_capture_test BEFORE PRIVATE
    "${adapter}" "${sample_root}" "${sample_root}/utils" "${sample_root}/renderer"
    "${REPOSITORY_DIR}/PxShared/include/foundation"
    "${NVCLOTH_DIR}/samples/external/DirectXTex/10.5.2016.2/include")
target_compile_definitions(scene_capture_test PRIVATE TEST_SAMPLE_BASE=1 NV_CLOTH_SAMPLE_HEADLESS=1 NOMINMAX)

foreach(scene IN LISTS sample_scenes)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${scene}")
    file(STRINGS "${scene}" declarations REGEX "^DECLARE_SCENE_NAME\\(")
    if(NOT declarations MATCHES "^DECLARE_SCENE_NAME\\(([A-Za-z_0-9]+),[ \t]*\"([^\"]+)\"\\)$")
        message(FATAL_ERROR "Could not read SampleBase registration in ${scene}")
    endif()
    set(scene_class "${CMAKE_MATCH_1}")
    set(display_name "${CMAKE_MATCH_2}")
    foreach(backend IN LISTS test_backends)
        set(test_name "sample_base.${backend}.${scene_class}")
        add_test(NAME "${test_name}" COMMAND scene_capture_test ${backend} sample "${display_name}")
        set_tests_properties("${test_name}" PROPERTIES LABELS "sample_base")
    endforeach()
endforeach()
