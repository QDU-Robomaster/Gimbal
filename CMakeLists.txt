# CMakeLists.txt for Gimbal

# Add module to include path
target_include_directories(xr PUBLIC ${CMAKE_CURRENT_LIST_DIR})
# Gimbal_SMC uses the SMC headers directly. The upstream SMC module manifest
# predates XRobot 1.0, so it is kept as a header dependency in this BSP.
target_include_directories(xr PUBLIC "${CMAKE_CURRENT_LIST_DIR}/../SMC")

# Auto-include source files
file(GLOB MODULE_GIMBAL_SRC
    "${CMAKE_CURRENT_LIST_DIR}/*.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/*.c"
)

target_sources(xr PRIVATE ${MODULE_GIMBAL_SRC})
