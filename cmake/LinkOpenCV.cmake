include(FetchContent)

macro(LinkOpenCV TARGET ACCESS)
    find_package(OpenCV QUIET)

    if(OpenCV_FOUND)
        message(STATUS "Found system OpenCV version: ${OpenCV_VERSION}")
        if(TARGET opencv_core)
            target_link_libraries(${TARGET} ${ACCESS} opencv_core opencv_imgproc opencv_highgui)
            if(TARGET opencv_calib3d)
                target_link_libraries(${TARGET} ${ACCESS} opencv_calib3d)
            elseif(TARGET opencv_geometry)
                target_link_libraries(${TARGET} ${ACCESS} opencv_geometry)
            endif()
            target_include_directories(${TARGET} ${ACCESS} ${OpenCV_INCLUDE_DIRS})
        else()
            target_link_libraries(${TARGET} ${ACCESS} ${OpenCV_LIBS})
            target_include_directories(${TARGET} ${ACCESS} ${OpenCV_INCLUDE_DIRS})
        endif()
    else()
        message(STATUS "OpenCV not found on system. Fetching and building from source...")

        FetchContent_Declare(
            opencv
            GIT_REPOSITORY https://github.com/opencv/opencv.git
            GIT_TAG        5.1.0
        )

        set(BUILD_LIST core,geometry,imgproc,highgui CACHE STRING "" FORCE)
        set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
        set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
        set(BUILD_PERF_TESTS OFF CACHE BOOL "" FORCE)
        set(BUILD_opencv_apps OFF CACHE BOOL "" FORCE)
        set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)

        FetchContent_GetProperties(opencv)

        if (NOT opencv_POPULATED)
            FetchContent_MakeAvailable(opencv)
            if(TARGET opencv_core)
                set_target_properties(opencv_core opencv_imgproc opencv_highgui PROPERTIES FOLDER ${PROJECT_NAME}/thirdparty)
            endif()
        endif()

        target_link_libraries(${TARGET} ${ACCESS} opencv_core opencv_geometry opencv_imgproc opencv_highgui)
        target_include_directories(${TARGET} ${ACCESS}
            ${opencv_SOURCE_DIR}/modules/core/include
            ${opencv_SOURCE_DIR}/modules/calib/include
            ${opencv_SOURCE_DIR}/modules/geometry/include
            ${opencv_SOURCE_DIR}/modules/imgproc/include
            ${opencv_SOURCE_DIR}/modules/highgui/include
            ${opencv_SOURCE_DIR}/modules/stereo/include
            ${CMAKE_BINARY_DIR}
            ${opencv_BINARY_DIR}
            ${opencv_BINARY_DIR}/modules
        )
    endif()
endmacro()
