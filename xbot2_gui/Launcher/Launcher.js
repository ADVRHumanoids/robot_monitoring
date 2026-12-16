

// process list updates after changes to custom processes
function requestProcessUpdate() {
    client.system.refreshProcessList()
}

function addCustomProcess(name, machine, container, cmd, visible, edit, prevName) {

    client.doRequestAsync('PUT', '/process/add_custom_command',
                          JSON.stringify(
                              {
                                  'process': name,
                                  'machine': machine,
                                  'docker': container,
                                  'cmd': cmd,
                                  'show_ui': visible,
                                  'edit': edit,
                                  'previous_name': prevName
                              })
                          )
    .then((res) => {
              requestProcessUpdate()
          })
    .catch((err) => {})

}

function deleteCustomProcess(name) {

    client.doRequestAsync('PUT', '/process/delete_custom_command/' + name, '')
    .then((res) => {
              requestProcessUpdate()
          })
    .catch((err) => {})

}

function customCommand(machine, command, timeout) {
    client.doRequestAsync('POST', '/process/custom_command',
                          JSON.stringify(
                              {
                                  'machine': machine,
                                  'command': command,
                                  'timeout': timeout
                              })
                          )
    .then((res) => {
              customCmd.setResult(res.retcode, res.stdout, res.stderr)
          })
    .catch((err) => {})
}

function processCmd(name, cmd, opt) {

    let body = {
        name: name,
        cmd: cmd,
        options: opt
    }

    client.doRequest('PUT',
                     '/process/' + name + '/command/' + cmd,
                     JSON.stringify(body),
                     function(msg){console.log(JSON.stringify(msg))})
}


function onProcessOutputReceived(consoleItem, msg) {

    let muted = root.processMutedState[msg.name]

    // handle output
    let prefix = '[' + msg.name + '] '

    if(msg.out.length > 0) {
        consoleItem.appendText(msg.name, msg.out, muted)
    }

    if(msg.err.length > 0) {
        consoleItem.appendText(msg.name, '<font color="red">' + prefix + msg.err + '</>', muted)
    }

}

function pluginCmd(name, cmd) {

    client.doRequest('PUT',
                     '/plugin/' + name + '/command/' + cmd,
                     '',
                     function(msg){console.log(JSON.stringify(msg))})
}
