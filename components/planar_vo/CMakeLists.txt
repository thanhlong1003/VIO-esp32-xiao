# Portable library: an ESP-IDF component on the XIAO, a plain static library elsewhere.
set(PVO_SRCS src/planar_vo.cpp src/camera_model.cpp src/image.cpp)
if(ESP_PLATFORM)
    idf_component_register(SRCS ${PVO_SRCS} INCLUDE_DIRS include)
else()
    add_library(planar_vo STATIC ${PVO_SRCS})
    target_include_directories(planar_vo PUBLIC include)
    target_compile_features(planar_vo PUBLIC cxx_std_17)
endif()
