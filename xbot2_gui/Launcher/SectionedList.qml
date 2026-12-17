import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts

import Common
import Font

// Rows grouped in titled, collapsible sections, each section in as many
// columns as fit. Rows go left, right, left, ... as in a grid, but every
// column stacks on its own: a row that grows moves only the rows under it.
//
// There is one row per name, whatever its section: a row that changes
// section is the same item, and slides to its new place. Rows are placed
// here, not by a layout, so that moves can be animated.
Item {

    // [{key, title, titleColor (optional), note (optional), names: [...]}],
    // in display order; empty sections are hidden
    property var sections: []
    // a row: has `required property string modelData`, the name
    property Component delegate
    // narrowest a row gets before a section drops a column
    property int minRowWidth: 280
    property int columnSpacing: 8
    property int rowSpacing: 6
    property int sectionSpacing: 16
    property int duration: 220

    readonly property int columns: Math.max(1, Math.floor((width + columnSpacing) / (minRowWidth + columnSpacing)))

    // section key -> true when collapsed
    property var collapsedSections: ({})

    function toggleSection(key) {
        let next = Object.assign({}, collapsedSections)
        next[key] = !next[key]
        collapsedSections = next
        relayout(true)
    }

    // place the rows again soon; animate: slide to the new places
    function relayout(animate) {
        if(animate) _pendingAnimate = true
        Qt.callLater(_flush)
    }

    //
    id: root
    implicitHeight: _height

    property real _height: 0
    property bool _pendingAnimate: false
    // set after the first rows are placed: rows that appear later fade in
    property bool _ready: false
    property string _signature: ''
    // key -> {item, target x, y, opacity, offset from the target}: what is
    // shown is target + offset * _k, and _k goes from 1 to 0 when moving
    property var _state: ({})
    property real _k: 0

    // every name once: the row items, created again only when the set of
    // names changes (a filter), not when a row changes section
    readonly property string _allNames: {
        let all = []
        for(const s of sections) all = all.concat(s.names ?? [])
        return Array.from(new Set(all)).sort().join('\n')
    }

    onSectionsChanged: {
        const sig = JSON.stringify(sections.map(s => [s.key, s.names ?? []]))
        if(sig === _signature) return
        _signature = sig
        relayout(true)
    }
    onWidthChanged: relayout(false)
    onColumnsChanged: relayout(true)
    on_KChanged: _apply()

    NumberAnimation {
        id: settle
        target: root
        property: '_k'
        from: 1
        to: 0
        duration: root.duration
        easing.type: Easing.OutCubic
    }

    function _flush() {
        const animate = _pendingAnimate && _ready
        _pendingAnimate = false
        _layout(animate)
    }

    function _layout(animate) {
        const cols = columns
        const colWidth = Math.max(0, (width - (cols - 1) * columnSpacing) / cols)

        let items = {}
        for(let i = 0; i < rows.count; i++) {
            const it = rows.itemAt(i)
            if(it) items[it.modelData] = it
        }

        // [key, item, x, y, opacity]
        let targets = []
        let y = 0
        let any = false

        for(let s = 0; s < sections.length; s++) {
            const sec = sections[s]
            const header = headers.itemAt(s)
            const names = sec.names ?? []
            if(!header) continue

            if(names.length === 0) {
                targets.push(['header:' + sec.key, header, 0, y, 0])
                continue
            }

            if(any) y += sectionSpacing
            any = true
            targets.push(['header:' + sec.key, header, 0, y, 1])
            y += header.height

            // collapsed: rows slide up under their header and fade
            if(collapsedSections[sec.key]) {
                for(const n of names) {
                    if(!items[n]) continue
                    const prev = _state[n]
                    targets.push([n, items[n], prev ? prev.tx : 0, y - 16, 0])
                }
                continue
            }

            y += rowSpacing
            let colY = new Array(cols).fill(y)
            names.forEach((n, i) => {
                const it = items[n]
                if(!it) return
                const c = i % cols
                it.width = colWidth
                targets.push([n, it, c * (colWidth + columnSpacing), colY[c], 1])
                colY[c] += it.height + rowSpacing
            })
            y = Math.max(...colY) - rowSpacing
        }

        _height = y

        let next = {}
        for(const [key, it, tx, ty, to] of targets) {
            const old = _state[key]
            if(old && old.item === it) {
                // from where it is shown now, or keep moving as it was
                next[key] = animate
                        ? {item: it, tx, ty, to, ox: it.x - tx, oy: it.y - ty, oo: it.opacity - to}
                        : {item: it, tx, ty, to, ox: old.ox, oy: old.oy, oo: old.oo}
            }
            else {
                // new: in place, fading in once the list is shown
                next[key] = {item: it, tx, ty, to, ox: 0, oy: 0, oo: animate && to > 0 ? -to : 0}
            }
        }
        _state = next

        if(targets.length > 0) _ready = true

        if(animate) {
            settle.stop()
            _k = 1
            settle.start()
        }
        _apply()
    }

    function _apply() {
        for(const key in _state) {
            const s = _state[key]
            const o = s.to + s.oo * _k
            s.item.x = s.tx + s.ox * _k
            s.item.y = s.ty + s.oy * _k
            s.item.opacity = o
            s.item.visible = o > 0.001
        }
    }

    function _forget(item) {
        let next = {}
        for(const key in _state) {
            if(_state[key].item !== item) next[key] = _state[key]
        }
        _state = next
    }

    MaterialSymbols {
        id: syms
    }

    Repeater {
        id: headers
        model: root.sections.length

        Item {
            id: header

            required property int index
            readonly property var section: root.sections[index] ?? ({})
            readonly property bool collapsed: !!root.collapsedSections[section.key]

            width: root.width
            height: titleRow.height + (noteLabel.visible ? noteLabel.implicitHeight + root.rowSpacing : 0)
            visible: false
            onHeightChanged: root.relayout(false)

            RowLayout {
                id: titleRow
                width: parent.width
                height: 44
                spacing: 8

                Label {
                    text: header.collapsed ? MaterialSymbolNames.chevronRight : MaterialSymbolNames.expandMore
                    font.family: syms.font.family
                    font.pixelSize: 20
                }

                Label {
                    text: header.section.title ?? ''
                    color: header.section.titleColor ?? Material.foreground
                    font.pixelSize: CommonProperties.font.h3
                    font.weight: Font.Medium
                    Layout.fillWidth: true
                    elide: Text.ElideRight
                }

                Label {
                    visible: header.collapsed
                    text: (header.section.names ?? []).length
                    color: CommonProperties.colors.secondaryText
                    font.pixelSize: 12
                }

                TapHandler {
                    onTapped: root.toggleSection(header.section.key)
                }

                HoverHandler {
                    cursorShape: Qt.PointingHandCursor
                }
            }

            Label {
                id: noteLabel
                y: titleRow.height + root.rowSpacing
                width: parent.width
                visible: (header.section.note ?? '') !== '' && !header.collapsed
                text: header.section.note ?? ''
                font.pixelSize: 12
                color: CommonProperties.colors.secondaryText
                wrapMode: Text.Wrap
            }
        }
    }

    Repeater {
        id: rows
        model: root._allNames === '' ? [] : root._allNames.split('\n')
        delegate: root.delegate

        onItemAdded: (index, item) => {
            item.visible = false
            item.heightChanged.connect(() => root.relayout(false))
            root.relayout(false)
        }
        onItemRemoved: (index, item) => root._forget(item)
    }
}
