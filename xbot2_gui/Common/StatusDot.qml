import QtQuick

// 12 px status dot. kind: 'ok', 'warn', 'err' (filled) or 'off' (hollow).
// busy makes it pulse while a transition is in progress.
Rectangle {

    property string kind: 'off'
    property bool busy: false

    //
    id: root

    implicitWidth: 12
    implicitHeight: 12
    radius: width / 2
    color: kind === 'off' ? 'transparent' : CommonProperties.colors.statusColor(kind)
    border.width: 2
    border.color: CommonProperties.colors.statusColor(kind)

    SequentialAnimation on opacity {
        running: root.busy
        loops: Animation.Infinite
        alwaysRunToEnd: true
        NumberAnimation { to: 0.3; duration: 550; easing.type: Easing.InOutSine }
        NumberAnimation { to: 1.0; duration: 550; easing.type: Easing.InOutSine }
    }
}
