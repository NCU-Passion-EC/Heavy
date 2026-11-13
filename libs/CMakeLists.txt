# Heavy/libs/CMakeLists.txt
cmake_minimum_required(VERSION 3.13)

# ==========================================
# 0. 公共接口头文件 (interface)
# ==========================================
add_library(rm_interface INTERFACE)
target_include_directories(rm_interface INTERFACE 
    ${CMAKE_CURRENT_SOURCE_DIR}/rm-common/interface/Inc
)

# ==========================================
# 1. 工具库 (utility) - 最底层，不依赖任何库
# ==========================================
file(GLOB RM_UTIL_SRC "rm-common/utility/Src/*.c")
# 加了 EXCLUDE_FROM_ALL，没被主工程链接就不编译
add_library(rm_utility STATIC EXCLUDE_FROM_ALL ${RM_UTIL_SRC})
target_include_directories(rm_utility PUBLIC 
    ${CMAKE_CURRENT_SOURCE_DIR}/rm-common/utility/Inc
)
target_link_libraries(rm_utility PUBLIC rm_interface)

# ==========================================
# 2. 算法库 (algorithm) - 依赖 utility
# ==========================================
file(GLOB RM_ALGO_SRC "rm-common/algorithm/Src/*.c")
add_library(rm_algorithm STATIC EXCLUDE_FROM_ALL ${RM_ALGO_SRC})
target_include_directories(rm_algorithm PUBLIC 
    ${CMAKE_CURRENT_SOURCE_DIR}/rm-common/algorithm/Inc
)
target_link_libraries(rm_algorithm PUBLIC rm_interface rm_utility m)

# ==========================================
# 3. 协议库 (protocol) - 依赖 utility
# ==========================================
file(GLOB RM_PROTO_SRC "rm-common/protocol/Src/*.c")
add_library(rm_protocol STATIC EXCLUDE_FROM_ALL ${RM_PROTO_SRC})
target_include_directories(rm_protocol PUBLIC 
    ${CMAKE_CURRENT_SOURCE_DIR}/rm-common/protocol/Inc
)
target_link_libraries(rm_protocol PUBLIC rm_utility rm_interface)

# ==========================================
# 4. 驱动库 (driver) - 依赖 utility，强依赖硬件 SPI/GPIO
# 如果你当前工程没链接它，它绝对不会被编译，不会报错
# ==========================================
file(GLOB RM_DRIVER_SRC "rm-common/driver/Src/*.c")
add_library(rm_driver STATIC EXCLUDE_FROM_ALL ${RM_DRIVER_SRC})
target_include_directories(rm_driver PUBLIC 
    ${CMAKE_CURRENT_SOURCE_DIR}/rm-common/driver/Inc
)
target_link_libraries(rm_driver PUBLIC rm_utility rm_interface)
