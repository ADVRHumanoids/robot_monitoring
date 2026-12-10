import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtCore

Item {

    property alias blobIds: drillTab.blobIds
    property alias motionTarget: motionTab.motionTarget
    property alias maxSpeed: motionTab.maxSpeed
    property alias joyXEnabled: motionTab.joyXEnabled
    property alias joyYEnabled: motionTab.joyYEnabled
    property alias joyZEnabled: motionTab.joyZEnabled
    property alias joyPitchEnabled: motionTab.joyPitchEnabled
    property alias joyYawEnabled: motionTab.joyYawEnabled
    property alias joyRollEnabled: motionTab.joyRollEnabled
    property bool motionMode: bar.currentIndex === 0
    property bool drillMode: bar.currentItem.text === 'Blob'
    property alias armEE: motionTab.armEE
    property alias armEEOptions: motionTab.armEEOptions
    property alias videoStreams: videoStreamCombo.model
    // from model and index: currentText does not notify when a new model keeps the current index
    readonly property string videoStream: videoStreamCombo.model?.[videoStreamCombo.currentIndex] ?? ''

    signal refreshVideoStreamsRequested()
    signal modeChanged()

    //
    id: root
    implicitHeight: lay.implicitHeight
    implicitWidth: lay.implicitWidth


    Settings {
        id: settings
        category: 'Drilling'
        property string videoStream
    }

    ColumnLayout {

        id: lay

        anchors.fill: parent


        TabBar {

            id: bar

            anchors {
                top: parent.top
                left: parent.left
                right: parent.right
            }

            onCurrentIndexChanged: root.modeChanged()

            TabButton {
                text: 'Jogging'
            }

            TabButton {
                text: 'Blob'
            }

            TabButton {
                text: 'Pattern'
            }

        }

        StackLayout {

            id: stack

            currentIndex: bar.currentIndex

            Layout.fillWidth: true
            Layout.fillHeight: true

            MotionTab {
                id: motionTab
            }

            DrillTab {
                id: drillTab
            }

            PatternTab {
                id: patternTab
            }
        }

        RowLayout {

            Layout.fillWidth: true

            Label {
                text: 'Video'
            }

            ComboBox {
                id: videoStreamCombo
                Layout.fillWidth: true
                onModelChanged: currentIndex = Math.max(0, find(settings.videoStream))
                onActivated: settings.videoStream = currentText
                // the stream name, not its whole rtsp url
                displayText: currentText.split('/').pop()
                // wide enough for the names, growing leftwards: the pane is on the window's right edge
                popup.width: Math.max(width, 320)
                popup.x: width - popup.width
                delegate: ItemDelegate {
                    required property string modelData
                    width: ListView.view.width
                    text: modelData.split('/').pop()
                }
            }

            Button {
                text: 'Refresh'
                onClicked: root.refreshVideoStreamsRequested()
            }
        }

    }

}
