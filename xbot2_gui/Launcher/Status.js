.pragma library

// How process statuses and plugin states look: a status kind for StatusDot
// and OutlinedCard ('ok', 'warn', 'err', 'off'), whether it is a transition,
// and the words for it.

// launcher statuses as sent by the server (see launcher.py, status_from_concert_entry)
function processKind(status) {
    switch(status) {
    case 'Killed': return 'err'
    case 'Running': return 'ok'
    case 'Waiting':
    case 'Killing': return 'warn'
    default: return 'off'       // Stopped, unknown
    }
}

// the card border: none for stopped processes, so that problems stand out
function processBorder(status) {
    return status === 'Stopped' || status === '' ? '' : processKind(status)
}

function processBusy(status) {
    return status === 'Waiting' || status === 'Killing'
}

function processActive(status) {
    return status === 'Running' || status === 'Waiting' || status === 'Killing'
}

function processStateText(status) {
    switch(status) {
    case 'Waiting': return 'starting…'
    case 'Killing': return 'stopping…'
    case 'unknown': return 'unreachable'
    case 'Killed': return 'failed'
    case '': return 'unknown'
    default: return status.toLowerCase()
    }
}

// xbot2 plugin states
function pluginKind(state) {
    switch(state) {
    case 'Aborted':
    case 'InitFailed': return 'err'
    case 'Running': return 'ok'
    case 'Starting':
    case 'Stopping': return 'warn'
    default: return 'off'
    }
}

function pluginBorder(state) {
    const k = pluginKind(state)
    return k === 'off' ? '' : k
}

function pluginBusy(state) {
    return state === 'Starting' || state === 'Stopping'
}

function pluginActive(state) {
    return state === 'Running' || state === 'Starting'
}

function pluginStateText(state) {
    switch(state) {
    case 'InitFailed': return 'failed to initialize'
    case '': return 'no data yet'
    default: return state.toLowerCase()
    }
}

// "14:02", or "3 Dec 14:02" when not today; '' without a time
function timeText(epochSeconds) {
    if(epochSeconds === null || epochSeconds === undefined) return ''
    const d = new Date(epochSeconds * 1000)
    const now = new Date()
    const hm = d.toLocaleTimeString(Qt.locale(), 'HH:mm')
    if(d.toDateString() === now.toDateString()) return hm
    return d.toLocaleDateString(Qt.locale(), 'd MMM') + ' ' + hm
}

// what a process row says under the name
function processSubtitle(p) {
    let parts = [p.category]
    const at = timeText(p.since)
    switch(p.status) {
    case 'Killed':
        parts.push((p.exitCode !== null && p.exitCode !== undefined && p.exitCode !== 0
                    ? `exited with code ${p.exitCode}` : 'stopped unexpectedly')
                   + (at ? ` at ${at}` : ''))
        break
    case 'unknown':
        parts.push(`${p.machine} not answering`)
        break
    case 'Waiting':
    case 'Killing':
        parts.push(processStateText(p.status))
        break
    default:
        // when it started or stopped is in the details (sinceText)
        parts.push(p.machine)
    }
    return parts.join(' · ')
}

// "Running since 16:39", "Stopped at 16:39"; '' when the time is unknown
// or already in the subtitle
function sinceText(p) {
    const at = timeText(p.since)
    if(!at) return ''
    switch(p.status) {
    case 'Running': return `Running since ${at}`
    case 'Stopped': return `Stopped at ${at}`
    default: return ''
    }
}
