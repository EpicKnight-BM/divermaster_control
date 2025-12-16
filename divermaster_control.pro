QT       += core gui widgets network concurrent

# Add the correct OpenGL module depending on Qt major version:
# for Qt6 use openglwidgets, for Qt5 use opengl
QT_MAJOR = $$QT_MAJOR_VERSION
greaterThan(QT_MAJOR, 5) {
    QT += openglwidgets
} else {
    QT += opengl
}

greaterThan(QT_MAJOR_VERSION, 4): QT += widgets

CONFIG += c++17
win32:LIBS += -lopengl32

# OpenCV: configure for MSVC / Qt using vcpkg layout.
# Adjust OPENCV_DIR if your vcpkg root differs.
win32 {
    # Set default vcpkg location if not overridden
    OPENCV_DIR = C:/vcpkg/installed/x64-windows

    message("Using OPENCV_DIR = $$OPENCV_DIR")

    INCLUDEPATH += $$OPENCV_DIR/include
    INCLUDEPATH += $$OPENCV_DIR/include/opencv4

    # Release libraries
    CONFIG(release, debug|release) {
        LIBS += -L$$OPENCV_DIR/lib
        LIBS += -lopencv_core4 \
                -lopencv_imgproc4 \
                -lopencv_imgcodecs4 \
                -lopencv_highgui4
    }

    # Debug libraries (note the 'd' suffix!)
    CONFIG(debug, debug|release) {
        LIBS += -L$$OPENCV_DIR/debug/lib
        LIBS += -lopencv_core4d \
                -lopencv_imgproc4d \
                -lopencv_imgcodecs4d \
                -lopencv_highgui4d
    }

    # Add DLL path for runtime execution
    PATH += $$OPENCV_DIR/bin
}


SOURCES += \
    main.cpp \
    mainwindow.cpp \
    sonarview.cpp \
    imu_udp.cpp

HEADERS += \
    mainwindow.h \
    sonarview.h \
    imu_udp.h \
    imu_filter.h \
    pointcloud_builder.h \
    geometry_generator.h

FORMS += \
    mainwindow.ui

# Default rules for deployment.
qnx: target.path = /tmp/$${TARGET}/bin
else: unix:!android: target.path = /opt/$${TARGET}/bin
!isEmpty(target.path): INSTALLS += target

# PCL / Eigen integration (vcpkg default layout)
# Adjust PCL_DIR if your vcpkg root differs. Set to your vcpkg installed triplet below.
PCL_DIR = C:/vcpkg/installed/x64-windows
message("Using PCL_DIR = $$PCL_DIR for PCL/Eigen integration")

# Prefer the vcpkg 'installed' layout if present, otherwise fall back to the vcpkg 'packages' layout.
exists($$PCL_DIR/include) {
    message("Found PCL installed layout at $$PCL_DIR")
    INCLUDEPATH += $$PCL_DIR/include
    INCLUDEPATH += $$PCL_DIR/include/pcl-1.11
    INCLUDEPATH += $$PCL_DIR/include/pcl
    INCLUDEPATH += $$PCL_DIR/include/eigen3
    # Link directories
    LIBS += -L$$PCL_DIR/lib
    PATH += $$PCL_DIR/bin
} else {
    PKG_PCL_DIR = C:/vcpkg/packages/pcl_x64-windows
    exists($$PKG_PCL_DIR/include) {
        message("Using PCL package layout at $$PKG_PCL_DIR")
        INCLUDEPATH += $$PKG_PCL_DIR/include
        INCLUDEPATH += $$PKG_PCL_DIR/include/pcl
        INCLUDEPATH += $$PKG_PCL_DIR/include/pcl-1.11
        INCLUDEPATH += $$PKG_PCL_DIR/include/eigen3
        # Link directories (packages layout also provides lib/bin)
        LIBS += -L$$PKG_PCL_DIR/lib
        PATH += $$PKG_PCL_DIR/bin
    } else {
        message("PCL not found in installed or packages layout; adding default PCL_DIR includes (may fail)")
        INCLUDEPATH += $$PCL_DIR/include
        INCLUDEPATH += $$PCL_DIR/include/pcl-1.11
        INCLUDEPATH += $$PCL_DIR/include/pcl
        INCLUDEPATH += $$PCL_DIR/include/eigen3
        LIBS += -L$$PCL_DIR/lib
        PATH += $$PCL_DIR/bin
    }
}
# If your PCL distribution uses a different layout (triplet or versioned folders),
# override PCL_DIR or LIBS/INCLUDEPATH externally.

# Add common PCL libs (adjust names if your distribution uses different suffixes)
CONFIG(release, debug|release) {
    LIBS += -lpcl_common \
            -lpcl_io \
            -lpcl_filters \
            -lpcl_io_ply
    # Link visualization only if the library file exists in the PCL_DIR layout.
    exists($$PCL_DIR/lib/pcl_visualization.lib) {
        LIBS += -lpcl_visualization
    } else: exists($$PCL_DIR/debug/lib/pcl_visualization.lib) {
        LIBS += -lpcl_visualization
    } else {
        message("pcl_visualization (release) not found in $$PCL_DIR/lib or $$PCL_DIR/debug/lib; skipping visualization linkage")
    }
}
CONFIG(debug, debug|release) {
    LIBS += -lpcl_commond \
            -lpcl_iod \
            -lpcl_filtersd \
            -lpcl_io_plyd
    # Link debug visualization only if present.
    exists($$PCL_DIR/lib/pcl_visualizationd.lib) {
        LIBS += -lpcl_visualizationd
    } else: exists($$PCL_DIR/debug/lib/pcl_visualizationd.lib) {
        LIBS += -lpcl_visualizationd
    } else {
        message("pcl_visualizationd (debug) not found in $$PCL_DIR/lib or $$PCL_DIR/debug/lib; skipping debug visualization linkage")
    }
}

# Ensure DLLs are on PATH at runtime
PATH += $$PCL_DIR/bin

# Add sources/headers for PCL-based pointcloud handling
SOURCES += \
    pcl_pointcloud.cpp

HEADERS += \
    pcl_pointcloud.h

# Add shaders as other files so they're included in the project
OTHER_FILES += \
    shaders/cube.vert \
    shaders/cube.frag