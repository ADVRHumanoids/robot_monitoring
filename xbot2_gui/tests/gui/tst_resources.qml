import QtQuick

import Common

import "lib.js" as T

// Exclusive resources in the Process tab: a process blocked by the holder of
// a resource is grayed out, says why, comes last among stopped processes,
// and offers stopping the holder or a force start, which asks first.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)
        const y = item => item.mapToItem(null, 0, 0).y

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        const system = t.window().items.home.client.system
        T.clickOn(t, 'text=Process')
        const panel = T.waitItem(t, 'processPanel', 10000)
        T.waitItem(t, 'objectName=process:self_check', 10000)

        // made-up processes: test_teleop runs and holds arm_control, which
        // test_controller needs; test_planner needs test_controller
        const arm = {name: 'arm_control', description: 'Sends commands to the arm joints'}
        const blocker = {resource: 'arm_control', holder: 'test_teleop', holder_status: 'Running', via: null}
        const common = {machine: 'local', visible: true, category: 'Tests', options: {}, depends: [],
                        exitCode: null, since: null, resources: [], blockedBy: []}
        system.processes = Object.assign({}, system.processes, {
            test_teleop: Object.assign({}, common, {name: 'test_teleop', status: 'Running', cmd: 'teleop',
                                                    resources: [arm]}),
            test_controller: Object.assign({}, common, {name: 'test_controller', status: 'Stopped',
                                                        cmd: 'controller', resources: [arm],
                                                        blockedBy: [blocker]}),
            test_planner: Object.assign({}, common, {name: 'test_planner', status: 'Stopped', cmd: 'planner',
                                                     depends: ['test_controller'],
                                                     blockedBy: [Object.assign({}, blocker, {via: 'test_controller'})]})
        })

        // grayed out, saying why, after the processes that can start
        const row = T.waitItem(t, 'objectName=process:test_controller')
        T.waitItem(t, 'text=test_controller')
        T.expect(t, t.findAll('text=blocked by test_teleop').length === 2, 'blocked subtitles')
        const selfCheck = t.find('objectName=process:self_check')
        t.wait(300)  // layout
        T.expect(t, y(selfCheck) <= y(row) && (y(selfCheck) < y(row) || selfCheck.x < row.x),
                 'blocked process listed before one that can start')
        const label = t.find('text=test_controller')
        T.expect(t, label.parent.opacity < 1, 'blocked process not grayed out')
        T.shot(t, 'blocked', out)

        // its play button opens the details instead of starting
        let sent = []
        const capture = (name, command, options, force) => sent.push({name, command, force})
        panel.processCommand.connect(capture)
        t.click(T.findWithin(row, c => c.tip === 'test_controller cannot start: arm_control is held by test_teleop'))
        T.waitItem(t, 'text=Resources')
        T.waitItem(t, 'text~=held by test_teleop</font>')
        T.expect(t, t.find('text=Blocked') === null, 'own reason repeated under Blocked')
        T.expect(t, sent.length === 0, `play on a blocked process sent ${JSON.stringify(sent)}`)
        t.wait(300)
        T.shot(t, 'details', out)

        // stop the holder
        T.clickOn(t, 'text=Stop test_teleop')
        T.waitFor(t, () => sent.length === 1, 2000, 'stop command')
        T.expect(t, sent[0].name === 'test_teleop' && sent[0].command === 'stop', `sent ${JSON.stringify(sent[0])}`)

        // force start asks first; cancel sends nothing
        T.clickOn(t, 'text=Force start…')
        T.waitItem(t, 'text=Start test_controller anyway?')
        T.waitItem(t, 'text~=arm_control is held by test_teleop\n')
        T.shot(t, 'force-dialog', out)
        T.clickOn(t, 'text=Cancel')
        T.waitGone(t, 'text=Start test_controller anyway?')
        T.expect(t, sent.length === 1, 'cancel sent a command')

        // start anyway: a start with force, nothing stopped
        T.clickOn(t, 'text=Force start…')
        T.clickOn(t, 'text=Start anyway')
        T.waitFor(t, () => sent.length === 2, 2000, 'force start command')
        panel.processCommand.disconnect(capture)
        T.expect(t, sent[1].name === 'test_controller' && sent[1].command === 'start' && sent[1].force === true,
                 `sent ${JSON.stringify(sent[1])}`)
        // the made-up processes are unknown to the server: dismiss its errors
        // (a dismissed toast slides offscreen but stays visible: dismiss
        // only the ones on screen, one per command)
        t.wait(1500)
        const onScreen = i => { const p = i.mapToItem(null, 0, 0); return p.x >= 0 && p.x < t.window().width }
        for(let i = 0; i < 2; i++) {
            const dismiss = t.findAll('text=Dismiss').find(onScreen)
            if(!dismiss) break
            t.click(dismiss)
            t.wait(800)
        }

        // a dependency's blocker, explained
        panel.reveal('test_planner')
        T.waitItem(t, 'text=Blocked')
        T.waitItem(t, 'text=test_controller needs arm_control, held by test_teleop')

        // force started: both run, and each shows it shares the resource
        let both = Object.assign({}, system.processes.test_controller, {status: 'Running', blockedBy: []})
        system.processes = Object.assign({}, system.processes, {test_controller: both})
        panel.reveal('test_controller')
        T.waitItem(t, 'text~=also held by test_teleop')

        // the filter finds processes by resource
        T.fill(t, 'placeholderText~=Filter by name', 'arm_con')
        T.waitGone(t, 'objectName=process:robot')
        T.waitItem(t, 'objectName=process:test_teleop')
        T.fill(t, 'placeholderText~=Filter by name', '')
        t.key(Qt.Key_Backspace)
        T.waitItem(t, 'objectName=process:robot')
    }
}
