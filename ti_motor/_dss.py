"""Newline-delimited JSON connection to TI's DSS TestServer."""

import json
import socket


class DSSClient:
    def __init__(self, host, port, timeout=20):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.connection = None
        self.reader = None

    def open(self):
        if self.connection is None:
            self.connection = socket.create_connection((self.host, self.port), timeout=self.timeout)
            try:
                self.reader = self.connection.makefile("rb")
            except BaseException:
                self.close()
                raise

    def close(self):
        if self.connection is None:
            return
        try:
            if self.reader is not None:
                self.reader.close()
        finally:
            self.connection.close()
            self.connection = None
            self.reader = None

    def execute(self, command):
        if self.connection is None:
            raise ConnectionError("DSS connection is closed")
        self.connection.sendall((json.dumps(command) + "\n").encode("utf-8"))
        reply = self.reader.readline()
        if not reply:
            raise ConnectionError("DSS server closed the connection")
        try:
            return json.loads(reply)
        except ValueError as error:
            raise ConnectionError("DSS server returned an invalid JSON reply") from error
