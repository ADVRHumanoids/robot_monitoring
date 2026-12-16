import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Common

// The start options of a process (its variants), as chips: a check option
// toggles, a combo option opens a menu of its choices. `values` is what the
// server's parse_start_options reads: {name: bool} for checks and
// {name: choice or 'Default'} for combos.
Flow {

    // name -> {type: 'check' | 'combo', options: ['Default', ...]}
    property var description: ({})
    property var values: ({})

    signal edited(var values)

    //
    id: root
    spacing: 8

    function valueOf(name) {
        const d = description[name]
        const v = values[name]
        if(d.type === 'combo') return v ?? 'Default'
        return !!v
    }

    function set(name, value) {
        let next = Object.assign({}, values)
        next[name] = value
        edited(next)
    }

    Repeater {

        model: Object.keys(root.description).sort()

        Chip {
            id: chip
            required property string modelData
            readonly property var desc: root.description[modelData]
            readonly property bool isCombo: desc.type === 'combo'
            readonly property var current: root.valueOf(modelData)

            text: isCombo ? (current === 'Default' ? modelData + '  ▾' : `${modelData}: ${current}  ▾`)
                          : modelData
            checkable: !isCombo
            checked: isCombo ? current !== 'Default' : current
            onClicked: {
                if(isCombo) choices.open()
                else root.set(modelData, checked)
            }

            Menu {
                id: choices
                y: chip.height
                Repeater {
                    model: chip.isCombo ? chip.desc.options : []
                    MenuItem {
                        required property string modelData
                        text: modelData
                        checkable: true
                        checked: modelData === chip.current
                        onTriggered: root.set(chip.modelData, modelData)
                    }
                }
            }
        }
    }
}
