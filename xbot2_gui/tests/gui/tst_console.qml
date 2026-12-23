import QtQuick

import "lib.js" as T

// The Process tab console: all processes by default, left as it is when a
// row opens, focused on a process, a searchable picker for several, mute, launcher
// messages attributed to their process, clear, and the line cap.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        // The tab bar is rebuilt as the first telemetry arrives.
        T.waitItem(t, 'text=Robot data streaming', 10000)
        T.clickOn(t, 'text=Process')
        const pane = T.waitItem(t, 'consolePane', 10000)
        const picker = () => t.find('consolePicker')
        const shown = () => t.find('consoleLines').count

        // all processes by default; the mock's processes print every second
        T.waitFor(t, () => pane.hasLine('robot', 'MOCK') && pane.hasLine('logger', 'MOCK'),
                  10000, 'output from robot and logger')
        T.expect(t, picker().text.startsWith('All processes'), `picker says "${picker().text}"`)

        // opening a row leaves the console as it is
        T.clickOn(t, 'text=logger')
        t.wait(500)
        T.expect(t, picker().text.startsWith('All processes'), `opening a row changed the console: "${picker().text}"`)

        // focused on one process
        pane.selectionRequested(['logger'])
        T.waitFor(t, () => picker().text.startsWith('logger'), 2000, 'console focused on logger')
        const lines = t.find('consoleLines')
        T.waitFor(t, () => lines.count > 0, 5000, 'logger lines')
        for(let i = 0; i < lines.count; i++) {
            T.expect(t, lines.model.get(i).proc === 'logger', `line of ${lines.model.get(i).proc} shown`)
        }
        T.shot(t, 'focused', out)

        // the picker adds a second process, with search
        // (the list on the left has the same names: count the picker's out)
        const sensorsBefore = t.findAll('text=sensors').length
        T.clickOn(t, 'consolePicker')
        T.waitFor(t, () => t.findAll('text=sensors').length === sensorsBefore + 1, 2000, 'picker entries')
        T.fill(t, 'placeholderText=Search processes', 'rob')
        T.waitFor(t, () => t.findAll('text=sensors').length === sensorsBefore, 2000, 'search to filter')
        // the picker's entry: the "robot" on the console's (right) half
        t.click(t.findAll('text=robot').find(i => i.mapToItem(null, 0, 0).x > 760))
        T.waitFor(t, () => picker().text.startsWith('2 processes'), 2000, 'two processes selected')
        T.shot(t, 'picker', out)
        t.key(Qt.Key_Escape)
        t.wait(400)

        // back to all
        T.clickOn(t, 'tip=Show all processes')
        T.waitFor(t, () => picker().text.startsWith('All processes'), 2000, 'all processes')

        // muted processes are left out of all
        pane.mutedProcesses = {robot: true}
        t.wait(1500)
        for(let i = 0; i < lines.count; i++) {
            T.expect(t, lines.model.get(i).proc !== 'robot', 'muted robot shown')
        }
        pane.mutedProcesses = {}

        // Replayed journal output keeps the original time in the local timezone.
        const recorded = new Date(2020, 0, 2, 3, 4, 5)
        pane.append('planner', 'replayed', false, recorded.getTime() / 1000)
        T.expect(t, lines.model.get(lines.count - 1).time === '03:04:05', 'lost journal time')

        // launcher messages belong to their process
        pane.append('launcher', '[planner] starting', false)
        T.expect(t, pane.hasLine('planner', 'starting'), 'launcher message not attributed to planner')

        // text is shown as text, not markup
        pane.append('planner', '<b>not bold</b> & co', false)
        T.expect(t, pane.hasLine('planner', '<b>not bold</b> & co'), 'line text changed')

        // clear
        T.clickOn(t, 'tip=Clear the console')
        T.waitFor(t, () => shown() < 5, 2000, 'console cleared')

        // the cap keeps the newest lines, shown ones included
        pane.maxLines = 50
        for(let i = 0; i < 80; i++) pane.append('test_proc', `line ${i}`, false)
        T.expect(t, pane.hasLine('test_proc', 'line 79') && !pane.hasLine('test_proc', 'line 0'),
                 'cap kept the wrong lines')
        T.expect(t, shown() <= 50, `${shown()} lines shown over a cap of 50`)
    }
}
