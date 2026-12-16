import QtQuick
import QtQuick.Controls

// Flat card with a soft 2 px border tinted by status
// ('ok', 'warn', 'err', 'off', or '' for neutral).
Control {

    property string status: ''

    //
    id: root

    padding: 14
    topPadding: 10
    bottomPadding: 10

    background: Rectangle {
        color: CommonProperties.colors.cardBackground
        radius: CommonProperties.geom.cardRadius
        border.width: 2
        border.color: CommonProperties.colors.statusBorder(root.status)
    }
}
