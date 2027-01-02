add_subdirectory(Chassis)
add_subdirectory(Heading)
add_subdirectory(Lift)
add_subdirectory(Spin)
add_subdirectory(Sbus)
target_sources(
        ${CMAKE_PROJECT_NAME}
        PRIVATE
                Application.cpp
        )
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR})
