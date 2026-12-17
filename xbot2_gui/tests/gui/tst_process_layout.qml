import QtQuick

import Common

import "lib.js" as T

// The process list's layout: columns stack on their own, so expanding a row
// leaves the other column where it is; details open smoothly; a process that
// changes status is the same row, sliding to its new section; a section
// collapses and opens again.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)
        let list = null
        // within the list: the view may scroll to show an expanded row
        const pos = item => item.mapToItem(list, 0, 0)

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        const system = t.window().items.home.client.system
        T.clickOn(t, 'text=Process')
        T.waitItem(t, 'processPanel', 10000)
        T.waitItem(t, 'objectName=process:robot', 10000)
        list = T.waitItem(t, 'processList')
        T.expect(t, list.columns >= 2, `${list.columns} columns at 1440 px`)

        // made-up stopped processes, enough for a few lines of rows
        let extra = {}
        for(let i = 1; i <= 6; i++) {
            const name = `test_row${i}`
            extra[name] = {name, status: 'Stopped', machine: 'local', visible: true, category: 'Tests',
                           cmd: 'true', options: {}, depends: [], exitCode: null, since: null}
        }
        system.processes = Object.assign({}, system.processes, extra)
        T.waitItem(t, 'objectName=process:test_row6')
        t.wait(400)

        // a row in the right column, the row on its left and the one below that
        const names = list.sections.find(s => s.key === 'stopped').names
        const cols = list.columns
        const i = names.findIndex((n, k) => k % cols === 1 && k - 1 + cols < names.length)
        T.expect(t, i >= 0, `no right-column row with a row under its left neighbour: ${names}`)
        const right = t.find(`objectName=process:${names[i]}`)
        const left = t.find(`objectName=process:${names[i - 1]}`)
        const leftBelow = t.find(`objectName=process:${names[i - 1 + cols]}`)
        T.expect(t, pos(right).x > pos(left).x && Math.abs(pos(right).y - pos(left).y) < 1,
                 'rows not side by side')

        // expanding the right row: its height grows over several frames, and
        // the left column stays put
        const leftY = pos(left).y
        const leftBelowY = pos(leftBelow).y
        const h0 = right.height
        T.clickOn(t, `text=${names[i]}`)
        let heights = []
        for(let k = 0; k < 12; k++) {
            heights.push(right.height)
            t.wait(25)
        }
        t.wait(300)
        const h1 = right.height
        T.expect(t, h1 > h0 + 40, `row did not expand: ${h0} -> ${h1}`)
        T.expect(t, heights.some(h => h > h0 + 1 && h < h1 - 1),
                 `no intermediate height while expanding: ${heights.join(' ')}`)
        T.expect(t, Math.abs(pos(left).y - leftY) < 1 && Math.abs(pos(leftBelow).y - leftBelowY) < 1,
                 `left column moved: ${leftY} -> ${pos(left).y}, ${leftBelowY} -> ${pos(leftBelow).y}`)
        T.shot(t, 'expanded', out)
        T.clickOn(t, `text=${names[i]}`)
        t.wait(400)

        // starting a process: the same row slides up to Running
        const row = t.find('objectName=process:test_row6')
        const stoppedY = pos(row).y
        let next = Object.assign({}, system.processes)
        next.test_row6 = Object.assign({}, next.test_row6, {status: 'Running'})
        system.processes = next
        let ys = []
        for(let k = 0; k < 12; k++) {
            ys.push(pos(row).y)
            t.wait(25)
        }
        t.wait(300)
        const runningY = pos(row).y
        T.expect(t, t.find('objectName=process:test_row6') === row, 'row created again on a status change')
        const stoppedTitle = t.findAll('text=Stopped').find(l => l.parent?.parent?.parent === list)
        T.expect(t, runningY < pos(stoppedTitle).y, 'row not in the Running section')
        T.expect(t, ys.some(v => v < stoppedY - 1 && v > runningY + 1),
                 `no intermediate position while moving: ${stoppedY} -> ${ys.join(' ')} -> ${runningY}`)
        T.shot(t, 'moved', out)

        // a section collapses (its rows hide) and opens again
        T.clickOn(t, 'text=Stopped')
        T.waitGone(t, 'objectName=process:test_row1')
        T.clickOn(t, 'text=Stopped')
        T.waitItem(t, 'objectName=process:test_row1')
    }
}
