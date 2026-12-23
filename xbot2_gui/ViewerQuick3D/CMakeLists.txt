add_library(xbot2_gui_viewerquick3d STATIC)

qt_add_qml_module(xbot2_gui_viewerquick3d
    URI ViewerQuick3D
    VERSION 1.0
    QML_FILES
    RobotModelNode.qml
    RobotModelNode.js
    CustomMesh.qml
    Axes3D.qml
    RobotModelViewer.qml
    RobotModelViewer.js
    PointCloud.qml
    NavViewer.qml
    NavScene.qml
    NavCameraInput.qml
    SOURCES
    meshgeometry.h
    meshgeometry.cpp
    cachedvisual.h
    cachedvisual.cpp
    pointcloudinstancetable.h
    pointcloudinstancetable.cpp
    heightmapgeometry.h
    heightmapgeometry.cpp
    pathribbongeometry.h
    pathribbongeometry.cpp
)

target_link_libraries(xbot2_gui_viewerquick3d PRIVATE Qt6::Quick3D xbot2_gui_msgs)

target_link_libraries(xbot2_gui PRIVATE xbot2_gui_viewerquick3dplugin)
