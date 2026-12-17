import QtQuick

Item {

    property bool connected: gamepad?.connected ?? false

    // null until the gamepad manager has loaded
    property var gamepad: loader.item ? loader.item.gamepad : null

    id: root

    onEnabledChanged: {
        if(gamepad) {
            gamepad.setEnabled(enabled)
        }
    }

    Loader {

        id: loader

        source: appData.hasGamepadCapability ? 'GamepadManager.qml' : 'GamepadManagerDummy.qml'

        onLoaded: {
            gamepad.setEnabled(root.enabled)
        }
    }

}
