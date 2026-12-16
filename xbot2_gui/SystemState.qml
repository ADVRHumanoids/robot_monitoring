import QtQuick

// What runs on the robot, for every page: processes and their status,
// plugins and their state, and what is wrong with them. Reached as
// client.system. Kept up to date from /process/get_list, proc_status and
// plugin_stats messages.
QtObject {

    property ClientEndpoint client

    // name -> {status, machine, visible}
    property var processes: ({})

    // name -> state ('Running', 'Aborted', ...)
    property var plugins: ({})

    // derived, recomputed on every change
    readonly property var failedProcesses: _derived.failed         // [name]
    readonly property var unreachableMachines: _derived.unreachable // [{machine, names}]
    readonly property var failedPlugins: _derived.failedPlugins    // [{name, state}]
    readonly property int runningPlugins: _derived.runningPlugins
    readonly property int pluginCount: Object.keys(plugins).length

    // shown as the Process tab badge
    readonly property int problemCount: failedProcesses.length + unreachableMachines.length
                                        + failedPlugins.length

    signal changed()

    //
    id: root

    readonly property var _failedPluginStates: ['Aborted', 'InitFailed']

    readonly property var _derived: {
        let failed = []
        let byMachine = {}
        for(const name of Object.keys(processes).sort()) {
            const p = processes[name]
            if(p.status === 'Killed') failed.push(name)
            else if(p.status === 'unknown') {
                if(!byMachine[p.machine]) byMachine[p.machine] = []
                byMachine[p.machine].push(name)
            }
        }
        let failedPlugins = []
        let runningPlugins = 0
        for(const name of Object.keys(plugins).sort()) {
            const state = plugins[name]
            if(_failedPluginStates.includes(state)) failedPlugins.push({name: name, state: state})
            if(state === 'Running') runningPlugins++
        }
        return {
            failed: failed,
            unreachable: Object.keys(byMachine).sort().map(m => ({machine: m, names: byMachine[m]})),
            failedPlugins: failedPlugins,
            runningPlugins: runningPlugins
        }
    }

    function refreshProcessList() {
        client.doRequestAsync('GET', '/process/get_list', '', true)
        .then((res) => {
                  let next = {}
                  // the answer is a list of processes
                  for(const p of (Array.isArray(res) ? res : [])) {
                      next[p.name] = {
                          status: p.status ?? processes[p.name]?.status ?? 'unknown',
                          machine: p.machine || 'local',
                          visible: p.visible !== false
                      }
                  }
                  processes = next
                  changed()
              })
        .catch((err) => {})
    }

    function _setStatus(name, status) {
        const p = processes[name]
        if(!p) {
            // a process we do not know yet: the list changed
            Qt.callLater(refreshProcessList)
            return
        }
        if(p.status === status) return
        let next = Object.assign({}, processes)
        next[name] = Object.assign({}, p, {status: status})
        processes = next
        changed()
    }

    function _setPlugins(msg) {
        let next = {}
        let different = false
        for(const name of Object.keys(msg)) {
            if(name === 'type' || typeof msg[name] !== 'object') continue
            next[name] = msg[name].state
            if(plugins[name] !== next[name]) different = true
        }
        if(!different && Object.keys(next).length === Object.keys(plugins).length) return
        plugins = next
        changed()
    }

    property Connections _clientConn: Connections {

        target: root.client

        function onIsConnectedChanged() {
            if(root.client.isConnected) {
                root.refreshProcessList()
            }
            else {
                root.processes = {}
                root.plugins = {}
                root.changed()
            }
        }

        function onObjectReceived(msg) {
            if(msg.type === 'proc_status') root._setStatus(msg.name, msg.status)
        }

        function onPluginStatMessageReceived(msg) {
            root._setPlugins(msg)
        }

        function onRobotConnectedChanged() {
            // plugin stats stop with the robot: their last state is not current
            if(!root.client.robotConnected && root.pluginCount > 0) {
                root.plugins = {}
                root.changed()
            }
        }
    }
}
