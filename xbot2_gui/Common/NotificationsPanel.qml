import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts

import Font

// All notifications of the session, opened from the bell in the navigation.
// Closing it marks everything read.
Popup {

    property NotificationStore store: CommonProperties.notifications

    // the panel opens beside the navigation rail (0 on phones)
    property real railWidth: 0

    // 'problems' (warnings and errors), 'all' or 'info'
    property string filter: 'problems'

    //
    id: root

    parent: Overlay.overlay
    x: railWidth
    y: 0
    width: Math.min(440, parent ? parent.width - railWidth : 440)
    height: parent ? parent.height : 600
    modal: true
    focus: true
    closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutside
    padding: 16
    topPadding: 12

    onClosed: store.markAllRead()

    enter: Transition {
        NumberAnimation { property: 'x'; from: root.railWidth - 40; to: root.railWidth; duration: 150; easing.type: Easing.OutCubic }
        NumberAnimation { property: 'opacity'; from: 0; to: 1; duration: 150 }
    }

    exit: Transition {
        NumberAnimation { property: 'opacity'; from: 1; to: 0; duration: 120 }
    }

    background: Rectangle {
        color: Qt.lighter(root.palette.window, 1.25)
        radius: 16
        Rectangle {
            // square off the corners against the navigation
            width: 16
            height: parent.height
            color: parent.color
        }
    }

    MaterialSymbols {
        id: syms
    }

    function shown(severity) {
        return filter === 'all' || (filter === 'info' ? severity === 0 : severity > 0)
    }

    function timeText(ms) {
        const d = new Date(ms)
        const now = new Date()
        const sameDay = d.toDateString() === now.toDateString()
        return sameDay ? d.toLocaleTimeString(Qt.locale(), 'hh:mm:ss')
                       : d.toLocaleString(Qt.locale(), 'dd MMM hh:mm')
    }

    readonly property int shownCount: {
        store.revision
        let n = 0
        for(let i = 0; i < store.entries.count; i++) {
            if(shown(store.entries.get(i).severity)) n++
        }
        return n
    }

    contentItem: ColumnLayout {

        spacing: 12

        // header
        RowLayout {
            Layout.fillWidth: true
            spacing: 4

            Label {
                text: 'Notifications'
                font.pixelSize: 20
                font.weight: Font.Medium
                Layout.fillWidth: true
            }

            Button {
                text: 'Mark all read'
                flat: true
                enabled: root.store.unreadErrors + root.store.unreadWarnings > 0
                onClicked: root.store.markAllRead()
            }

            ToolButton {
                objectName: 'closeNotifications'
                text: MaterialSymbolNames.close
                font.family: syms.font.family
                font.pixelSize: 20
                Accessible.name: 'Close notifications'
                onClicked: root.close()
            }
        }

        // filter
        RowLayout {
            Layout.fillWidth: true
            spacing: 0

            Repeater {
                model: [
                    {key: 'all', label: 'All'},
                    {key: 'problems', label: 'Errors and warnings'},
                    {key: 'info', label: 'Info'}
                ]

                Button {
                    required property var modelData
                    text: modelData.label
                    checkable: true
                    checked: root.filter === modelData.key
                    flat: !checked
                    highlighted: checked
                    Layout.fillWidth: true
                    onClicked: root.filter = modelData.key
                }
            }
        }

        // entries
        ListView {

            id: list
            Layout.fillWidth: true
            Layout.fillHeight: true
            clip: true
            spacing: 6
            model: root.store.entries
            boundsBehavior: Flickable.StopAtBounds
            ScrollBar.vertical: ScrollBar {}

            delegate: Item {

                id: entry
                required property int index
                required property real time
                required property int severity
                required property string source
                required property string text
                required property int count
                required property bool unread
                required property string actionPage
                required property string actionTarget

                width: list.width
                height: root.shown(severity) ? card.implicitHeight : 0
                visible: root.shown(severity)

                OutlinedCard {

                    id: card
                    width: parent.width
                    status: unread ? (severity === 2 ? 'err' : severity === 1 ? 'warn' : '') : ''
                    padding: 12
                    topPadding: 10
                    bottomPadding: 10

                    background: Rectangle {
                        color: unread ? CommonProperties.colors.cardBackground : 'transparent'
                        radius: CommonProperties.geom.cardRadius
                        border.width: 2
                        border.color: CommonProperties.colors.statusBorder(card.status)
                    }

                    contentItem: RowLayout {

                        spacing: 12

                        StatusDot {
                            kind: severity === 2 ? 'err' : severity === 1 ? 'warn' : 'off'
                            Layout.alignment: Qt.AlignTop
                            Layout.topMargin: 4
                        }

                        ColumnLayout {
                            spacing: 2
                            Layout.fillWidth: true

                            Label {
                                text: entry.text
                                font.weight: unread ? Font.Medium : Font.Normal
                                Layout.fillWidth: true
                                wrapMode: Text.Wrap
                                textFormat: Text.PlainText
                            }

                            Label {
                                text: [source, root.timeText(time), count > 1 ? `×${count}` : '']
                                      .filter(s => s !== '').join(' · ')
                                font.pixelSize: 12
                                color: CommonProperties.colors.secondaryText
                                Layout.fillWidth: true
                                elide: Text.ElideRight
                            }

                            Label {
                                visible: actionPage !== ''
                                text: `Open in ${actionPage}`
                                font.pixelSize: 13
                                font.weight: Font.Medium
                                color: CommonProperties.colors.accent
                                Layout.topMargin: 2

                                TapHandler {
                                    onTapped: {
                                        root.store.actionRequested(actionPage, actionTarget)
                                        root.close()
                                    }
                                }

                                HoverHandler {
                                    cursorShape: Qt.PointingHandCursor
                                }
                            }
                        }
                    }
                }
            }

            Label {
                visible: root.shownCount === 0
                anchors.centerIn: parent
                width: parent.width - 32
                horizontalAlignment: Text.AlignHCenter
                wrapMode: Text.Wrap
                text: root.store.entries.count === 0 ? 'No notifications'
                      : root.filter === 'info' ? 'No info messages'
                      : 'No warnings or errors'
                color: CommonProperties.colors.secondaryText
            }
        }

        Button {
            text: 'Clear all'
            flat: true
            enabled: root.store.entries.count > 0
            onClicked: root.store.clear()
        }
    }
}
