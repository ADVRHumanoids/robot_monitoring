import QtQuick
import QtQuick3D.Helpers

// The user's hold on a NavScene's camera, over its View3D: orbit in free
// mode, zoom with the wheel or a two-finger pinch in chase and top (in free
// mode the orbit controller zooms). Disable it to leave the view alone.
Item {

    id: root

    property NavScene navScene
    // false while something above the view (e.g. Joy's pads) uses the pointer
    property bool inputEnabled: true

    OrbitCameraController {
        anchors.fill: parent
        camera: root.navScene.camera
        origin: root.navScene.cameraPivot
        enabled: root.navScene.viewMode === 'free'
        // The orbit drag handler can take the pointer from a pressed joypad.
        mouseEnabled: root.inputEnabled
    }

    // pinch: where nothing above the view (e.g. the joypads) takes the touches
    WheelHandler {
        enabled: root.inputEnabled && root.navScene.viewMode !== 'free'
        onWheel: function(event) {
            if(event.angleDelta.y > 0) root.navScene.zoomIn()
            else root.navScene.zoomOut()
        }
    }

    PinchHandler {
        enabled: root.inputEnabled && root.navScene.viewMode !== 'free'
        target: null
        minimumPointCount: 2
        maximumPointCount: 2
        property real startDistance: root.navScene.distance
        onActiveChanged: if(active) startDistance = root.navScene.distance
        onActiveScaleChanged: {
            if(active && activeScale > 0) root.navScene.setDistance(startDistance / activeScale)
        }
    }
}
