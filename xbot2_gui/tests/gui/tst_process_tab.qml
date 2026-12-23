import QtQuick

import Common

import "lib.js" as T

// The Process tab: processes grouped by status with failures on top,
// filtering, hidden processes, details, kill confirmation, start options,
// starting a process and a plugin for real, failed plugins, opening a
// process from a notification, and the console on a phone.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)
        const y = item => item.mapToItem(null, 0, 0).y

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        const system = t.window().items.home.client.system
        T.clickOn(t, 'text=Process')
        const panel = T.waitItem(t, 'processPanel', 10000)
        T.waitItem(t, 'objectName=process:robot', 10000)
        T.waitItem(t, 'text=Running')
        T.waitItem(t, 'objectName=process:self_check')

        // failures go above running processes
        system.processes = Object.assign({}, system.processes, {
            test_failed: {name: 'test_failed', status: 'Killed', machine: 'local', visible: true,
                          category: 'Tests', cmd: 'false', options: {}, depends: [], exitCode: 3, since: null},
            test_far: {name: 'test_far', status: 'unknown', machine: 'test@nowhere', visible: true,
                       category: 'Tests', cmd: 'sleep 1', options: {}, depends: [], exitCode: null, since: null},
            test_hidden: {name: 'test_hidden', status: 'Stopped', machine: 'local', visible: false,
                          category: 'Tests', cmd: 'true', options: {}, depends: [], exitCode: null, since: null},
            test_options: {name: 'test_options', status: 'Stopped', machine: 'local', visible: true,
                           category: 'Tests', cmd: 'true', depends: ['robot', 'test_far'], exitCode: null, since: null,
                           options: {sim: {type: 'check', options: ['Default', 'sim']},
                                     mode: {type: 'combo', options: ['Default', 'fast', 'safe']}}}
        })
        const killed = T.waitItem(t, 'text=Killed')
        const unreachable = T.waitItem(t, 'text=Unreachable')
        const running = T.waitItem(t, 'text=Running')
        const stopped = T.waitItem(t, 'text=Stopped')
        t.wait(300)  // layout
        T.expect(t, y(killed) < y(unreachable) && y(unreachable) < y(running) && y(running) < y(stopped),
                 'sections not in the order Killed, Unreachable, Running, Stopped')
        T.waitItem(t, 'text~=exited with code 3')
        T.waitItem(t, 'text~=test@nowhere not answering')
        T.expect(t, t.find('objectName=process:test_hidden') === null, 'hidden process shown')
        T.shot(t, 'sections', out)

        // filter
        T.fill(t, 'placeholderText~=Filter by name', 'perception')
        T.waitGone(t, 'objectName=process:robot')
        T.waitItem(t, 'objectName=process:sensors')
        T.fill(t, 'placeholderText~=Filter by name', '')
        t.key(Qt.Key_Backspace)
        T.waitItem(t, 'objectName=process:robot')

        // hidden processes on request
        T.clickOn(t, 'text=Show 1 hidden process')
        T.waitItem(t, 'objectName=process:test_hidden')

        // details: command, dependencies with their status, start options
        T.clickOn(t, 'text=test_options')
        T.waitItem(t, 'text=Command')
        t.wait(300)  // scrolled into view
        T.waitItem(t, 'text~=unreachable')   // test_far, a dependency
        T.waitItem(t, 'text=Start options')

        // options reach the start command in the server's format
        let sent = null
        const capture = (name, command, options) => { if(name === 'test_options') sent = {command, options} }
        panel.processCommand.connect(capture)
        T.clickOn(t, 'text=sim')
        T.clickOn(t, 'text=mode')
        T.clickOn(t, 'text=fast')
        T.waitItem(t, 'text~=mode: fast')
        t.wait(400)  // the menu closes
        const optionsRow = t.find('objectName=process:test_options')
        const startButton = T.findWithin(optionsRow, c => c.text === 'Start')
        t.click(startButton)
        T.waitFor(t, () => sent !== null, 2000, 'start command')
        panel.processCommand.disconnect(capture)
        T.expect(t, sent.command === 'start' && sent.options.sim === true && sent.options.mode === 'fast',
                 `start sent ${JSON.stringify(sent)}`)
        T.shot(t, 'details', out)
        // the made-up process is unknown to the server: dismiss its error
        T.clickOn(t, 'text=Dismiss')
        t.wait(800)

        // kill asks first; cancel keeps it running
        T.clickOn(t, 'text=planner')
        T.clickOn(t, 'text=Kill…')
        T.waitItem(t, 'text=Kill planner?')
        T.clickOn(t, 'text=Cancel')
        T.waitGone(t, 'text=Kill planner?')
        t.wait(1500)
        T.expect(t, system.statusOf('planner') === 'Running', 'planner not running after cancelling kill')

        // start a one-shot process for real: it runs over SSH, not in tmux,
        // so its status stays Stopped; the launcher reports it in the console
        panel.reveal('self_check')
        t.wait(400)
        const selfCheck = t.find('objectName=process:self_check')
        t.click(T.findWithin(selfCheck, c => c.tip === 'Start self_check'))
        const consolePane = t.find('consolePane')
        T.waitFor(t, () => consolePane.hasLine('self_check', 'success'), 15000, 'self_check success in the console')

        // clean up the made-up processes
        let real = Object.assign({}, system.processes)
        for(const n of ['test_failed', 'test_far', 'test_hidden', 'test_options']) delete real[n]
        system.processes = real

        // plugins: below the processes, in the same column
        const homing = T.waitItem(t, 'objectName=plugin:homing', 10000)
        panel.scrollTo(t.find('processPanelScroll'), 'plugin:homing')
        t.wait(300)
        T.waitFor(t, () => system.plugins.homing?.state === 'Stopped', 10000, 'homing stopped')
        t.click(T.findWithin(homing, c => c.tip === 'Start homing'))
        T.waitFor(t, () => system.plugins.homing?.state === 'Running', 10000, 'homing to run')
        T.shot(t, 'plugins', out)
        t.click(T.findWithin(t.find('objectName=plugin:homing'), c => c.tip === 'Stop homing'))
        T.waitFor(t, () => system.plugins.homing?.state === 'Stopped', 10000, 'homing to stop')

        // a failed plugin: own section and tab badge
        system.plugins = Object.assign({}, system.plugins, {
            test_plugin: {name: 'test_plugin', state: 'Aborted', cpu: -1, period: 0}
        })
        T.waitItem(t, 'text=Failed')
        T.waitItem(t, 'objectName=plugin:test_plugin')
        T.expect(t, t.find('pluginsSection').badge === 1, `plugins badge ${t.find('pluginsSection').badge}`)
        panel.reveal('test_plugin')
        T.waitFor(t, () => panel.expandedPlugin === 'test_plugin', 2000, 'plugin revealed')
        let plugins = Object.assign({}, system.plugins)
        delete plugins.test_plugin
        system.plugins = plugins

        // a notification opens the process it is about
        T.clickOn(t, 'text=Home')
        T.waitItem(t, 'text=Latest notifications')
        CommonProperties.notifications.actionRequested('Process', 'logger')
        T.waitItem(t, 'objectName=process:logger')
        T.waitFor(t, () => panel.expandedProcess === 'logger', 3000, 'logger expanded')

        // phone: the console is the other view
        T.setWindowSize(t, 412, 900)
        t.wait(800)
        T.clickOn(t, 'text=Show in console')
        T.waitItem(t, 'consolePicker')
        T.expect(t, t.find('consolePicker').text.startsWith('logger'), 'console not focused on logger')
        T.shot(t, 'phone-console', out)
    }
}
