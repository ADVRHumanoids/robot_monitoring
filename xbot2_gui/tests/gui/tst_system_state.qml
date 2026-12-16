import QtQuick

import "lib.js" as T

// client.system, the process and plugin state every page reads: the full
// process info from the list, plugin stats, and statuses that stop
// arriving turning unknown (the machine is not answering).
QtObject {

    function run(t) {
        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        const system = T.waitFor(t, () => t.window().items?.home?.client?.system, 5000, 'client.system')

        // process info from /process/get_list
        T.waitFor(t, () => system.processes.robot !== undefined, 10000, 'robot in the process list')
        const robot = system.processes.robot
        T.expect(t, robot.cmd.includes('robot.py'), `robot cmd is "${robot.cmd}"`)
        T.expect(t, robot.machine === 'mock@robot', `robot machine is "${robot.machine}"`)
        T.expect(t, robot.category === 'Robot', `robot category is "${robot.category}"`)
        T.expect(t, typeof robot.options === 'object', 'robot has no options object')
        T.expect(t, Array.isArray(robot.depends), 'robot has no depends list')
        T.waitFor(t, () => system.statusOf('robot') === 'Running', 10000, 'robot running')

        // plugins: listed, then with stats
        T.waitFor(t, () => system.pluginCount > 0, 10000, 'plugin list')
        T.waitFor(t, () => Object.values(system.plugins).some(p => p.state === 'Running' && p.period > 0),
                  10000, 'a running plugin with its period')

        // a status not refreshed turns unknown; one never seen does not
        system.processes = Object.assign({}, system.processes, {
            test_stale: {name: 'test_stale', status: 'Running', machine: 'test@far', visible: true},
            test_local: {name: 'test_local', status: 'Running', machine: 'test@near', visible: true}
        })
        system._seen['test_stale'] = Date.now() - 60000
        T.waitFor(t, () => system.statusOf('test_stale') === 'unknown', 3000, 'stale status to turn unknown')
        T.expect(t, system.unreachableMachines.some(m => m.machine === 'test@far'), 'test@far not unreachable')
        t.wait(1500)
        T.expect(t, system.statusOf('test_local') === 'Running', 'a status never seen expired')
        T.expect(t, system.statusOf('robot') === 'Running', 'robot expired while its status arrives')
    }
}
