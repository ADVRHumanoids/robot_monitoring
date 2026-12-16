import QtQuick

// What runs on the robot, for every page: processes and their status,
// plugins and their state, and what is wrong with them. Reached as
// client.system. Kept up to date from /process/get_list, proc_status,
// /plugin/get_list and plugin_stats messages.
QtObject {

    property ClientEndpoint client

    // name -> {name, status, machine, visible, category, cmd, docker,
    //          is_custom, options, depends, exitCode, since, resources,
    //          blockedBy}
    // options: the start options description (the server's 'cmdline');
    // exitCode and since (seconds, epoch) only when the server sends them;
    // resources: [{name, description}] it uses while it runs, a resource
    // being held by one running process at a time; blockedBy: why it cannot
    // start now, [{resource, holder, holder_status, via}] (via: the
    // dependency needing it), empty when it can
    property var processes: ({})

    // name -> {name, state, cpu, period}; state '' until the first stats
    property var plugins: ({})

    // a status not refreshed for this long is not current: the machine is
    // not answering (the server sends every status on each poll, and none
    // for a machine it cannot reach)
    property int staleAfterMs: 5000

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

    function processNames() {
        return Object.keys(processes).sort()
    }

    function statusOf(name) {
        return processes[name]?.status ?? ''
    }

    function refreshProcessList() {
        client.doRequestAsync('GET', '/process/get_list', '', true)
        .then((res) => {
                  let next = {}
                  // the answer is a list of processes
                  for(const p of (Array.isArray(res) ? res : [])) {
                      next[p.name] = _processEntry(p, processes[p.name])
                  }
                  processes = next
                  changed()
              })
        .catch((err) => {})
    }

    function refreshPluginList() {
        client.doRequestAsync('GET', '/plugin/get_list', '', true)
        .then((res) => {
                  let next = {}
                  for(const name of (res?.plugins ?? [])) {
                      next[name] = plugins[name] ?? {name: name, state: '', cpu: -1, period: 0}
                  }
                  plugins = next
                  changed()
              })
        .catch((err) => {})
    }

    //
    id: root

    readonly property var _failedPluginStates: ['Aborted', 'InitFailed']

    // name -> time (ms) of the last status received; not a bound property,
    // so that statuses arriving unchanged do not trigger bindings
    property var _seen: ({})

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
            const state = plugins[name].state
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

    function _processEntry(p, previous) {
        const status = p.status ?? previous?.status ?? 'unknown'
        return {
            name: p.name,
            status: status,
            machine: p.machine || 'local',
            visible: p.visible !== false,
            category: p.category || 'default',
            cmd: p.cmd || '',
            docker: p.docker || '',
            is_custom: !!p.is_custom,
            options: p.cmdline || {},
            depends: p.depends || [],
            exitCode: p.exit_code ?? previous?.exitCode ?? null,
            since: p.since ?? (previous?.status === status ? previous?.since : null) ?? null,
            resources: p.resources || [],
            blockedBy: p.blocked_by ?? previous?.blockedBy ?? []
        }
    }

    function _setStatus(msg) {
        const name = msg.name
        const p = processes[name]
        if(!p) {
            // a process we do not know yet: the list changed
            Qt.callLater(refreshProcessList)
            return
        }
        _seen[name] = Date.now()
        const exitCode = msg.exit_code ?? p.exitCode
        const since = msg.since ?? (p.status === msg.status ? p.since : null)
        const blockedBy = msg.blocked_by ?? p.blockedBy
        if(p.status === msg.status && p.exitCode === exitCode && p.since === since
                && JSON.stringify(p.blockedBy) === JSON.stringify(blockedBy)) return
        let next = Object.assign({}, processes)
        next[name] = Object.assign({}, p, {status: msg.status, exitCode: exitCode, since: since,
                                           blockedBy: blockedBy})
        processes = next
        changed()
    }

    function _expireStale() {
        const now = Date.now()
        let next = null
        for(const name of Object.keys(processes)) {
            // statuses that never came from the server (none seen) do not expire
            const seen = _seen[name]
            if(seen === undefined || now - seen <= staleAfterMs) continue
            if(processes[name].status === 'unknown') continue
            next = next ?? Object.assign({}, processes)
            next[name] = Object.assign({}, processes[name], {status: 'unknown'})
        }
        if(next) {
            processes = next
            changed()
        }
    }

    function _setPlugins(msg) {
        let next = {}
        let different = false
        for(const name of Object.keys(msg)) {
            if(name === 'type' || typeof msg[name] !== 'object') continue
            const m = msg[name]
            const prev = plugins[name]
            next[name] = {
                name: name,
                state: m.state ?? '',
                cpu: m.run_time ?? -1,
                period: m.expected_period ?? 0
            }
            if(!prev || prev.state !== next[name].state || prev.cpu !== next[name].cpu
                     || prev.period !== next[name].period) different = true
        }
        // plugins listed but without stats keep their entry
        for(const name of Object.keys(plugins)) {
            if(!(name in next)) next[name] = plugins[name]
        }
        if(!different) return
        plugins = next
        changed()
    }

    property Timer _staleTimer: Timer {
        interval: 1000
        repeat: true
        running: root.client?.isConnected ?? false
        onTriggered: root._expireStale()
    }

    property Connections _clientConn: Connections {

        target: root.client

        function onIsConnectedChanged() {
            root._seen = {}
            if(root.client.isConnected) {
                root.refreshProcessList()
                if(root.client.robotConnected) root.refreshPluginList()
            }
            else {
                root.processes = {}
                root.plugins = {}
                root.changed()
            }
        }

        function onObjectReceived(msg) {
            if(msg.type === 'proc_status') root._setStatus(msg)
        }

        function onPluginStatMessageReceived(msg) {
            root._setPlugins(msg)
        }

        function onRobotConnectedChanged() {
            if(root.client.robotConnected) {
                root.refreshPluginList()
            }
            // plugin stats stop with the robot: their last state is not current
            else if(root.pluginCount > 0) {
                root.plugins = {}
                root.changed()
            }
        }
    }
}
