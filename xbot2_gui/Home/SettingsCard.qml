import QtQuick
import QtQuick.Layouts
import QtQuick.Controls

import Common

// A settings card: a title and setting rows separated by thin lines.
OutlinedCard {
    id: card
    property string title
    default property alias rows: rowsColumn.data
    Layout.fillWidth: true
    padding: 0
    topPadding: 0
    bottomPadding: 4
    contentItem: ColumnLayout {
        spacing: 0
        Label {
            text: card.title
            font.pixelSize: CommonProperties.font.h3
            font.weight: Font.Medium
            Layout.margins: 14
            Layout.bottomMargin: 6
        }
        ColumnLayout {
            id: rowsColumn
            spacing: 0
            Layout.fillWidth: true
        }
    }
}
