cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Manipulator)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

file(GLOB_RECURSE USER_APP_SOURCES "APP/Src/*.c")
file(GLOB_RECURSE USER_BSP_SOURCES "BSP/Src/*.c")

# 将抓取到的文件加入编译
target_sources(${CMAKE_PROJECT_NAME} PRIVATE 
    ${USER_APP_SOURCES} 
    ${USER_BSP_SOURCES}
)

# 暴露头文件路径
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    APP/Inc
    BSP/Inc
)

# 1. 引入 libs 目录（创建出上面定义的各个库目标）
add_subdirectory(../libs ${CMAKE_CURRENT_BINARY_DIR}/libs_build)

# 2. 按需链接你需要的模块
# 假设你的 F4 工程用到了所有模块：
set(MY_LIBS 
    rm_algorithm 
    rm_protocol 
    rm_utility
    rm_driver
)

# 3. 链接到主工程
target_link_libraries(${CMAKE_PROJECT_NAME} ${MY_LIBS})

# 4. 【极其关键】给需要接触硬件的库注入 MCU 宏和 HAL 库
# 纯算法库不需要 HAL，但 driver 和 protocol 强依赖 HAL 及外设
target_compile_definitions(rm_protocol PUBLIC RM_MCU_STM32H7)
target_compile_definitions(rm_utility PUBLIC RM_MCU_STM32H7)
target_compile_definitions(rm_driver PUBLIC 
    RM_MCU_STM32H7
    # 下面是因为dirver库里默认是C板的BMI088配置，这里要改成H7对应的
    BMI088_USING_SPI_UNIT=hspi2
    ACC_CS_GPIO_Port=GPIOC
    ACC_CS_Pin=GPIO_PIN_0
    GYRO_CS_GPIO_Port=GPIOC
    GYRO_CS_Pin=GPIO_PIN_3
)

target_link_libraries(rm_protocol PUBLIC stm32cubemx)
target_link_libraries(rm_utility PUBLIC stm32cubemx)
target_link_libraries(rm_driver PUBLIC stm32cubemx)

# 版本信息注入：生成 version.h + BUILD_* 宏（git describe）
include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/version.cmake)
rm_define_build_version(${CMAKE_PROJECT_NAME})
