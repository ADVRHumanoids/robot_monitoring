import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts
import QtCore

import Common
import Font

import "Status.js" as S

// Process output. Shows every process (muted ones excluded), or a
// selection: opening a process in the list focuses the console on it, and
// the picker in the header selects several, with search.
Item {

    // client.system, for the process names and statuses
    property var system
    // process name -> true when muted
    property var mutedProcesses: ({})
    // processes shown; empty = all
    property var selected: []
    // lines kept, oldest dropped first
    property int maxLines: 5000

    signal selectionRequested(var names)

    // a line of output; launcher messages "[proc] text" are attributed to proc
    function append(proc, text, isError, timestamp) {
        let source = 'process'
        if(proc === 'launcher') {
            const m = /^\[([^\]]+)\] ?([\s\S]*)$/.exec(text)
            if(m) {
                proc = m[1]
                text = m[2]
            }
            source = 'launcher'
        }
        const date = timestamp > 0 ? new Date(timestamp * 1000) : new Date()
        const time = date.toLocaleTimeString(Qt.locale(), 'HH:mm:ss')
        const shown = isShown(proc)
        for(const line of text.split('\n')) {
            const entry = {time: time, proc: proc, text: line, error: isError, launcher: source === 'launcher'}
            allLines.append(entry)
            if(shown) shownLines.append(entry)
        }
        if(allLines.count > maxLines) {
            // shown lines are the kept lines that pass the filter, in order:
            // drop as many of them as there are shown among the dropped
            const extra = allLines.count - maxLines
            let shownExtra = 0
            for(let i = 0; i < extra; i++) {
                if(isShown(allLines.get(i).proc)) shownExtra++
            }
            allLines.remove(0, extra)
            if(shownExtra > 0) shownLines.remove(0, shownExtra)
        }
        if(!shown) return
        // not on the list's count changing: at the cap it stays the same
        if(follow) Qt.callLater(_scrollToEnd)
        else newOutput = true
    }

    function isShown(proc) {
        return selected.length === 0 ? !mutedProcesses[proc] : selected.includes(proc)
    }

    // true when a line of proc contains text (for tests)
    function hasLine(proc, text) {
        for(let i = 0; i < allLines.count; i++) {
            const l = allLines.get(i)
            if(l.proc === proc && l.text.includes(text)) return true
        }
        return false
    }

    function clear() {
        allLines.clear()
        shownLines.clear()
        _resumeFollow()
    }

    function copyShown() {
        let txt = []
        for(let i = 0; i < shownLines.count; i++) {
            const l = shownLines.get(i)
            txt.push(`${l.time} [${l.proc}] ${l.text}`)
        }
        appData.copyToClipboard(txt.join('\n'))
    }

    //
    id: root

    // true: the newest line is kept in view. Scrolling up stops it;
    // scrolling back to the end, or "Show new output", resumes it
    property bool follow: true
    // lines were added below while not following
    property bool newOutput: false

    function _scrollToEnd() {
        if(!follow) return
        // after a long jump the end is estimated from the lines created so
        // far, and wrapped lines are taller: repeat until it is reached
        for(let i = 0; i < 5; i++) {
            list.forceLayout()
            list.positionViewAtEnd()
            list.forceLayout()
            const end = list.originY + list.contentHeight - list.height
            if(list.contentY >= end - 1) break
        }
    }

    function _resumeFollow() {
        follow = true
        newOutput = false
        Qt.callLater(_scrollToEnd)
    }

    onSelectedChanged: _rebuild()
    onMutedProcessesChanged: _rebuild()

    function _rebuild() {
        shownLines.clear()
        for(let i = 0; i < allLines.count; i++) {
            const l = allLines.get(i)
            if(isShown(l.proc)) shownLines.append(l)
        }
        // other lines: the place scrolled to is gone
        _resumeFollow()
    }

    // a process's own color, by its place among the process names, as the
    // per-process consoles had it: the status shows in the picker and list
    readonly property list<string> nameColors: [
        '#82AAFF', '#89DDFF', '#C792EA', '#A6E3A1',
        '#9CCFD8', '#B4BEFE', '#7DCFFF', '#A1EFD3'
    ]

    readonly property var _names: root.system ? Object.keys(root.system.processes).sort() : []

    function _colorOf(proc) {
        return nameColors[(_names.indexOf(proc) + 1) % nameColors.length]
    }

    // problems first, then by name
    function _pickerNames(filter) {
        const rank = {err: 0, warn: 1, ok: 2, off: 3}
        const t = filter.trim().toLowerCase()
        const names = root.system ? root.system.processNames() : []
        return names.filter(n => t === '' || n.toLowerCase().includes(t))
                    .sort((a, b) => (rank[S.processKind(root.system.statusOf(a))]
                                     - rank[S.processKind(root.system.statusOf(b))]) || a.localeCompare(b))
    }

    function _toggle(name) {
        selectionRequested(selected.includes(name) ? selected.filter(n => n !== name)
                                                   : selected.concat([name]))
    }

    ListModel { id: allLines }
    ListModel { id: shownLines }

    Settings {
        category: 'console'
        property alias fontSize: root.fontSize
    }

    property int fontSize: 12
    onFontSizeChanged: Qt.callLater(_scrollToEnd)

    MaterialSymbols {
        id: syms
    }

    ColumnLayout {

        anchors.fill: parent
        spacing: 0

        RowLayout {

            Layout.fillWidth: true
            Layout.leftMargin: 8
            Layout.bottomMargin: 4
            spacing: 0

            Label {
                text: 'Console'
                font.pixelSize: CommonProperties.font.h3
                font.weight: Font.Medium
                rightPadding: 8
            }

            Button {
                id: pickerButton
                objectName: 'consolePicker'
                flat: true
                text: root.selected.length === 0 ? 'All processes'
                      : root.selected.length === 1 ? root.selected[0]
                      : `${root.selected.length} processes`
                Layout.maximumWidth: 220
                onClicked: picker.open()

                // the arrow from the bundled symbols font: U+25BE is missing
                // from Android's fonts
                contentItem: RowLayout {
                    spacing: 2
                    Label {
                        text: pickerButton.text
                        font: pickerButton.font
                        elide: Text.ElideRight
                        Layout.fillWidth: true
                    }
                    Label {
                        text: MaterialSymbolNames.expandMore
                        font.family: MaterialSymbolNames.emptyFont.font.family
                        font.pixelSize: 20
                    }
                }
            }

            SmallToolButton {
                visible: root.selected.length > 0
                glyph: MaterialSymbolNames.close
                tip: 'Show all processes'
                onClicked: root.selectionRequested([])
            }

            Item { Layout.fillWidth: true }

            SmallToolButton {
                glyph: MaterialSymbolNames.arrowDown
                tip: root.follow ? 'Following new output' : 'Follow new output'
                checkable: true
                checked: root.follow
                onToggled: {
                    if(checked) root._resumeFollow()
                    else root.follow = false
                }
            }

            SmallToolButton {
                glyph: MaterialSymbolNames.copy
                tip: 'Copy the lines shown'
                onClicked: root.copyShown()
            }

            SmallToolButton {
                glyph: MaterialSymbolNames.clean
                tip: 'Clear the console'
                onClicked: root.clear()
            }

            SmallToolButton {
                id: moreButton
                glyph: MaterialSymbolNames.moreVert
                tip: 'Console options'
                onClicked: moreMenu.open()

                Menu {
                    id: moreMenu
                    y: moreButton.height
                    MenuItem {
                        text: 'Larger text'
                        enabled: root.fontSize < 20
                        onTriggered: root.fontSize += 1
                    }
                    MenuItem {
                        text: 'Smaller text'
                        enabled: root.fontSize > 8
                        onTriggered: root.fontSize -= 1
                    }
                }
            }
        }

        Rectangle {

            Layout.fillWidth: true
            Layout.fillHeight: true
            radius: CommonProperties.geom.cardRadius
            color: Qt.darker(CommonProperties.colors.cardBackground, 1.25)

            ListView {

                id: list
                objectName: 'consoleLines'
                anchors.fill: parent
                anchors.margins: 10
                clip: true
                model: shownLines
                boundsBehavior: Flickable.StopAtBounds
                ScrollBar.vertical: ScrollBar {
                    id: scrollBar
                    active: true
                }

                // lines wrap differently, or fewer fit
                onWidthChanged: Qt.callLater(root._scrollToEnd)
                onHeightChanged: Qt.callLater(root._scrollToEnd)

                // scrolling by hand: wheel, touch, or the scroll bar (which
                // does not count as a movement of the list)
                property real _lastY: 0
                onContentYChanged: {
                    const up = contentY < _lastY
                    _lastY = contentY
                    if(!moving && !scrollBar.pressed) return
                    if(up) root.follow = false
                    else if(!root.follow && contentY >= originY + contentHeight - height - 1) root._resumeFollow()
                }

                delegate: Item {

                    id: line
                    required property string time
                    required property string proc
                    required property string text
                    required property bool error
                    required property bool launcher

                    width: ListView.view.width
                    implicitHeight: lineText.implicitHeight + 2

                    Text {
                        id: lineText
                        width: parent.width
                        textFormat: Text.StyledText
                        wrapMode: Text.WrapAnywhere
                        font.family: 'monospace'
                        font.pixelSize: root.fontSize
                        color: line.error ? CommonProperties.colors.statusErr
                                          : line.launcher ? CommonProperties.colors.secondaryText
                                                          : root.palette.text
                        // the time and name are markup; the line itself is escaped
                        text: `<font color="${Qt.darker(CommonProperties.colors.secondaryText, 1.3)}">${line.time}</font> `
                              + `<font color="${root._colorOf(line.proc)}">${line.proc}</font>  `
                              + line.text.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;')
                    }
                }
            }

            Label {
                anchors.centerIn: parent
                visible: list.count === 0
                text: root.selected.length === 0 ? 'No output yet' : 'No output from the processes selected'
                color: CommonProperties.colors.secondaryText
            }

            Button {
                visible: root.newOutput && !root.follow
                text: 'Show new output'
                highlighted: true  // opaque, over the lines
                anchors { horizontalCenter: parent.horizontalCenter; bottom: parent.bottom; bottomMargin: 12 }
                onClicked: root._resumeFollow()
            }
        }
    }

    // searchable selection of several processes; scales to many
    Popup {

        id: picker
        parent: pickerButton
        y: pickerButton.height
        width: Math.min(320, root.width - 16)
        padding: 8
        focus: true
        onOpened: {
            search.text = ''
            search.forceActiveFocus()
        }

        contentItem: ColumnLayout {

            spacing: 4

            TextField {
                id: search
                placeholderText: 'Search processes'
                Layout.fillWidth: true
            }

            CheckDelegate {
                text: 'All processes'
                checked: root.selected.length === 0
                onClicked: root.selectionRequested([])
                Layout.fillWidth: true
            }

            MenuSeparator {
                Layout.fillWidth: true
            }

            ListView {

                id: pickerList
                model: picker.opened ? root._pickerNames(search.text) : []
                clip: true
                Layout.fillWidth: true
                Layout.preferredHeight: Math.min(contentHeight, 320)
                ScrollBar.vertical: ScrollBar {}

                delegate: CheckDelegate {

                    id: entry
                    required property string modelData
                    width: ListView.view.width
                    checked: root.selected.includes(modelData)
                    onClicked: root._toggle(modelData)
                    Accessible.name: modelData

                    contentItem: RowLayout {
                        spacing: 10
                        StatusDot {
                            kind: S.processKind(root.system?.statusOf(entry.modelData) ?? '')
                        }
                        Label {
                            text: entry.modelData
                            elide: Text.ElideRight
                            Layout.fillWidth: true
                        }
                        Label {
                            visible: !!root.mutedProcesses[entry.modelData]
                            text: MaterialSymbolNames.volumeOff
                            font.family: syms.font.family
                            font.pixelSize: 16
                            color: CommonProperties.colors.secondaryText
                        }
                    }
                }
            }

            Label {
                visible: pickerList.count === 0
                text: 'No process matches'
                color: CommonProperties.colors.secondaryText
                Layout.alignment: Qt.AlignHCenter
            }
        }
    }
}
