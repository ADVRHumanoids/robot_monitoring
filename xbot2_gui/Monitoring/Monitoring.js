.import "/qt/qml/Main/sharedData.js" as SharedData
.import Common 1.0 as Common
let error = Common.CommonProperties.notifications.error
let info = Common.CommonProperties.notifications.info

let vbattCurrentThreshold = 49.5

// link positions last drawn by the 3D view
let lastDrawnPos = []

function moved(pos) {
    let changed = pos.length !== lastDrawnPos.length
    for(let i = 0; !changed && i < pos.length; i++) {
        changed = Math.abs(pos[i] - lastDrawnPos[i]) > 1e-4
    }
    if(changed) {
        lastDrawnPos = Array.from(pos)
    }
    return changed
}

function jsCallback(js) {

    root.lastJointStateMs = Date.now()

    // the 3D model follows every message, so it moves smoothly; bars and
    // values are refreshed by Monitoring.qml's timer at a lower rate
    // Skipped while the view is not on screen (phone Telemetry pane) and
    // while no joint moved: every update makes the whole window redraw.
    // the Control pane (index 1) is off screen on a phone showing Telemetry
    const viewerShown = root.isCurrentPage && robotViewer && robotViewer.visible
                        && (root.currentPane < 0 || root.currentPane === 1)
    if(!viewerShown) {
        // not drawn now: the first message once it is visible again redraws it
        lastDrawnPos = []
    }
    else if(moved(js.linkPos)) {
        robotViewer.updateRobotState(js,
                                     robotViewer.robotState,
                                     'linkPos')
    }

    addJointStatePoint(livePlot, js)

    root.refreshIfDue(false)

    for(let aux of Object.keys(js.aux)) {
        barPlot.addAuxType(aux)
    }

    if(js.vbatt > 0 && js.vbatt < vbattCurrentThreshold) {
        error(`battery voltage V_batt =  ${js.vbatt} V`, 'PMS')
        vbattCurrentThreshold = js.vbatt - 0.5
    }

    if(js.vbatt > vbattCurrentThreshold + 2) {
        vbattCurrentThreshold = js.vbatt - 0.5
    }

}


function objCallback(obj) {

    if(obj.type === 'joint_device_info') {

        jointDevice.known = true

        jointDevice.filterActive = obj.filter_active

        jointDevice.filterCutoff = obj.filter_cutoff_hz

        if(jointDevice.jointActive && !obj.joint_active) {
            error('Safety triggered', 'robot')
        }

        jointDevice.jointActive = obj.joint_active

    }
    else if(obj.type === 'joint_fault_state') {
        root.applyFaultStates(obj.joints, obj.stamp, true)
    }
}


// notify fault detection and clearing, one notification per fault code
// (prev: joint -> previous state, states: joint -> new state)
function notifyFaults(prev, states) {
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
        error(`fault ${code} on ${detected[code].join(', ')}`, 'robot')
    }
    for(const code of Object.keys(cleared)) {
        info(`fault ${code} cleared on ${cleared[code].join(', ')}`, 'robot')
    }
}

function addJointStateSeries(livePlot, jName, fieldName) {

    Common.CommonProperties.plot.addJointStateSeriesRequested(jName, fieldName)

    // if(livePlot === null) {
    //     error('Live plot unavailable: open the "Plot" panel', 'Plot')
    //     return
    // }

    // let seriesName = jName + '/' + fieldName

    // let props = Object()
    // props.type = 'joint_state'
    // props.jIndex = 0
    // props.jName = jName
    // props.fieldName = fieldName

    // livePlot.addSeries(seriesName, props)

}

function addJointStatePoint(livePlot, msg) {

    if(livePlot === null) {
        return
    }

    // iterate over current series
    for(let [seriesName, seriesData] of Object.entries(livePlot.currSeries)) {

        // get series properties
        let props = seriesData.properties

        // is it a joint series?
        if(props.type !== 'joint_state') {
            continue
        }

        // recompute jIndex if needed
        if(SharedData.jointNames[props.jIndex] !== props.jName) {
            props.jIndex = SharedData.jointNames.indexOf(props.jName)
        }

        // compute relative time
        let t = msg.stamp ?? appData.getTimeNs() * 1e-9

        if(livePlot.initialTime < 0) {
            livePlot.initialTime = t
        }

        t = t - livePlot.initialTime

        // get value from msg
        let val = msg[props.fieldName][props.jIndex]

        // add point to plot
        livePlot.addPoint(seriesData, t, val)

    }
}


function setFilterActive(active) {

    client.doRequest('POST', '/joint/safety/set_filter_active?active=' + active,
                     '',
                     (msg) =>
                     {
                         if(!msg.success) {
                             console.error(msg.message)
                         }
                     })
}

function setFilterProfile(profile) {

    client.doRequest('POST', '/joint/safety/set_filter_profile?profile=' + profile,
                     '',
                     (msg) =>
                     {
                         if(!msg.success) {
                             console.error(msg.message)
                         }
                     })
}

function setSafetyState(ok, cli=undefined) {

    let client = cli ? cli : root.client

    client.doRequest('POST', '/joint/safety/set_enabled?enabled=' + ok,
                     '',
                     (msg) =>
                     {
                         if(!msg.success) {
                             console.error(msg.message)
                         }
                     })
}
