import QtQuick
import QtQuick.Layouts
import QtQuick.Controls

import Audio
import Common

// Rows of the Audio card in the GUI settings.
ColumnLayout {

    spacing: 0

    SettingRow {
        title: 'Audio capture'
        description: 'Send this device\'s microphone to the robot.'

        Switch {
            id: asrSwitch
            padding: 0
            Accessible.name: 'Audio capture'
            checked: AudioBroadcaster.active
            onClicked: AudioBroadcaster.active = checked
        }
    }

    SettingRow {
        title: 'Source'

        ComboBox {
            model: AudioBroadcaster.devices
            Accessible.name: 'Audio source'
            Layout.preferredWidth: 240
            onCurrentTextChanged: AudioBroadcaster.currentDevice = currentText
        }
    }

    SettingRow {
        title: 'Level'
        description: AudioBroadcaster.active ? '' : 'Turn on audio capture to see the level.'

        Rectangle {
            Layout.preferredWidth: 240
            Layout.preferredHeight: 6
            radius: 3
            color: Qt.rgba(1, 1, 1, 0.1)
            Accessible.role: Accessible.ProgressBar
            Accessible.name: `Audio level ${(AudioBroadcaster.level * 100).toFixed(0)} %`

            Rectangle {
                width: parent.width * Math.max(0, Math.min(1, AudioBroadcaster.level))
                height: parent.height
                radius: 3
                color: CommonProperties.colors.statusOk
                visible: AudioBroadcaster.active
            }
        }
    }
}
