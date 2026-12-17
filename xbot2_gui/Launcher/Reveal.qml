import QtQuick
import QtQuick.Layouts

// The details of an expandable row: shown when `open`, growing and shrinking
// its height (and fading) instead of appearing at once, so that the rows
// under it slide.
Item {

    property bool open: false
    property real leftMargin: 0
    property real rightMargin: 0
    property real bottomMargin: 0
    property alias spacing: body.spacing
    default property alias content: body.data

    //
    id: root

    // 0 closed, 1 open
    property real _f: open ? 1 : 0
    Behavior on _f {
        NumberAnimation {
            duration: 180
            easing.type: Easing.OutCubic
        }
    }

    implicitHeight: (body.implicitHeight + bottomMargin) * _f
    visible: _f > 0
    clip: true

    ColumnLayout {
        id: body
        x: root.leftMargin
        width: root.width - root.leftMargin - root.rightMargin
        opacity: root._f
    }
}
