import QtQuick

import Common

// The robot's health, for every page: joint faults, the safety state of the
// joints and the battery, with their notifications. Reached as client.robot.
// Kept up to date from GET /joint_faults, joint_fault_state and
// joint_device_info messages, and the joint states.
QtObject {

    id: root

    property ClientEndpoint client

    // joint name -> fault state (see the server's joint_faults.py)
    property var faultStates: ({})
    // robot time [s] of the latest fault state, and local time it arrived:
    // durations are computed in robot time (simulation time included)
    property real faultStamp: NaN
    property real faultRxMs: 0

    // joints enabled (false: the safety stopped them); unknown until the
    // first joint_device_info
    property bool jointActiveKnown: false
    property bool jointActive: false

    // a battery voltage below this [V] is notified, again every further
    // 0.5 V; 0 turns it off. From the server (joint_states:
    // battery_low_voltage in its configuration)
    property real batteryLowVoltage: 0
    property real _batteryThreshold: batteryLowVoltage

    onBatteryLowVoltageChanged: _batteryThreshold = batteryLowVoltage

    function loadFaults() {
        // older servers have no such route: no fault state then
        // notified: a fault already active when the GUI connects is news to
        // its user (the state is empty after _reset, so only active faults
        // are, and a push that came first leaves nothing new to notify)
        client.doRequestAsync('GET', '/joint_faults', '', true)
            .then(res => root._applyFaultStates(res.joints, res.stamp, true))
            .catch(() => {})
    }

    function _applyFaultStates(joints, stamp, notify) {
        if(notify) {
            _notifyFaults(faultStates, joints ?? {})
        }
        const s = Object.assign({}, faultStates)
        for(const j of Object.keys(joints ?? {})) {
            s[j] = joints[j]
        }
        faultStates = s
        if(typeof stamp === 'number') {
            faultStamp = stamp
            faultRxMs = Date.now()
        }
    }

    // fault detection and clearing, one notification per fault code
    // (prev: joint -> previous state, states: joint -> new state)
    function _notifyFaults(prev, states) {
        const detected = {}
        const cleared = {}
        const add = (map, code, j) => (map[code] = map[code] ?? []).push(j)
        for(const j of Object.keys(states)) {
            const p = prev[j]
            const s = states[j]
            if(s.active && (!p || !p.active || p.report !== s.report)) {
                add(detected, s.report, j)
            }
            else if(!s.active && p && p.active) {
                add(cleared, p.report, j)
            }
        }
        for(const code of Object.keys(detected)) {
            CommonProperties.notifications.error(`fault ${code} on ${detected[code].join(', ')}`, 'robot')
        }
        for(const code of Object.keys(cleared)) {
            CommonProperties.notifications.info(`fault ${code} cleared on ${cleared[code].join(', ')}`, 'robot')
        }
    }

    function _checkBattery(vbatt) {
        if(batteryLowVoltage <= 0 || !(vbatt > 0)) {
            return
        }
        if(vbatt < _batteryThreshold) {
            CommonProperties.notifications.error(`battery voltage V_batt = ${vbatt.toFixed(1)} V`, 'PMS')
            _batteryThreshold = vbatt - 0.5
        }
        // recovered (charged or replaced): notified again below the limit
        else if(vbatt > batteryLowVoltage + 1) {
            _batteryThreshold = batteryLowVoltage
        }
    }

    function _reset() {
        faultStates = {}
        faultStamp = NaN
        faultRxMs = 0
        jointActiveKnown = false
        _batteryThreshold = batteryLowVoltage
    }

    property Connections _clientConn: Connections {

        target: root.client

        function onFinalized() {
            root.loadFaults()
        }

        function onIsConnectedChanged() {
            if(!root.client.isConnected) {
                root._reset()
            }
        }

        function onJointStateReceived(js) {
            root._checkBattery(js.vbatt)
        }

        function onObjectReceived(msg) {
            if(msg.type === 'joint_fault_state') {
                root._applyFaultStates(msg.joints, msg.stamp, true)
            }
            else if(msg.type === 'joint_device_info') {
                if(root.jointActiveKnown && root.jointActive && !msg.joint_active) {
                    CommonProperties.notifications.error('Safety triggered', 'robot')
                }
                root.jointActive = msg.joint_active
                root.jointActiveKnown = true
            }
        }
    }
}
