// Standalone CPU1/CPU2 server. Startup never loads or resumes firmware.
load(java.lang.System.getenv("SCRPITING_ROOT") + "/examples/TestServer/TestServer.js");

// The TI example calls ServerSocket(port) for each core. Keep both listeners local.
var ServerSocket = function(port) {
    return new java.net.ServerSocket(port, 1, java.net.InetAddress.getByName("127.0.0.1"));
};

var configuration = {
    configFile: arguments[0],
    timeout: 60000,
    logFile: arguments[2],
    sessions: [
        {name: "Texas Instruments XDS110 USB Debug Probe_0/C28xx_CPU1"},
        {name: "Texas Instruments XDS110 USB Debug Probe_0/C28xx_CPU2"}
    ]
};
var server = new TestServer(configuration, Number(arguments[1]));
server.addHandlers({
    prepareRamEntry: function(session, command) {
        try {
            if (!session.target.isHalted()) throw "CPU must be halted";
            session.options.setBoolean("RestartOnSymbolLoad", false);
            session.options.setBoolean("ResetOnRestart", false);
            session.options.setBoolean("AutoRunToLabelOnRestart", false);
            session.memory.verifyProgram(command.program);
            session.symbol.load(command.program);
            session.target.restart();
            if (!session.target.isHalted() ||
                    Number(session.memory.readRegister("PC")) !== Number(command.entry)) {
                throw "CPU did not stop at its RAM entry";
            }
            var result = {status: "OK"};
            if (command.gate) {
                result.gateAddress = Number(session.expression.evaluate("(unsigned long)&ramDebugStage"));
            }
            return result;
        } catch (error) {
            return {status: "FAIL", message: String(error)};
        }
    },
    inspect: function(session, command) {
        var connected = session.target.isConnected();
        var halted = connected ? session.target.isHalted() : null;
        var readPC = connected && (halted || !command.haltedPcOnly);
        return {status: "OK", connected: connected, halted: halted,
            pc: readPC ? Number(session.memory.readRegister("PC")) : null};
    },
    ramStartupState: function(session, command) {
        try {
            if (command.core === "cpu1") {
                return {status: "OK",
                    address: Number(session.expression.evaluate("(unsigned long)&ramDebugStage")),
                    stage: Number(session.expression.evaluate("ramDebugStage"))};
            }
            if (command.core !== "cpu2") throw "Unexpected core";
            return {status: "OK",
                initialized: Number(session.expression.evaluate("motorVars_M6.flagInitializeDone")),
                isr: Number(session.expression.evaluate("motorVars_M3.ISRCount"))};
        } catch (error) {
            return {status: "FAIL", message: String(error)};
        }
    },
    verifyProgram: function(session, command) {
        try {
            session.memory.verifyProgram(command.program);
            session.symbol.load(command.program);
            return {status: "OK"};
        } catch (error) {
            return {status: "FAIL", message: String(error)};
        }
    },
    resolveAddresses: function(session, command) {
        try {
            var fields = {};
            for (var key in command.fields) {
                var expression = "motorVars_M1." + command.fields[key];
                fields[key] = {
                    address: Number(session.expression.evaluate("(unsigned long)&(" + expression + ")")),
                    words: Number(session.expression.evaluate("sizeof(" + expression + ")"))
                };
            }
            return {status: "OK", fields: fields};
        } catch (error) {
            return {status: "FAIL", message: String(error)};
        }
    }
});
try {
    server.run();
} finally {
    server.shutdown();
}
java.lang.System.exit(0);
