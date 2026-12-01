import socket
import json

class DSSClient:
    def __init__(self, host, port, timeout=20):
        self.host = host
        self.port = port
        self.is_connected = 0
        self.timeout = timeout
        self.connection = None
        self.reader = None

    def open(self):
        if(self.is_connected!=1):
            print("Connecting to port ["+str(self.port)+"] at ["+str(self.host)+"]\n")
            s = socket.create_connection((self.host, self.port), timeout=self.timeout)
            if(s):
                self.connection = s
                self.reader = s.makefile('rb')
                self.is_connected = 1
            else:
                self.connection = None
                self.is_connected = 0
                raise Exception("Remote server at port- "+str(self.port)+" on "+str(self.host)+" seems to be down(or not started)\n")
        else:
            print("Connection already established\n")
        
    def close(self):
        if(self.is_connected):
            self.reader.close()
            self.connection.close()
            self.reader = None
            self.connection = None
            self.is_connected=0
        else:
            print("Connection already closed\n")
            
    def execute(self,cmd):
        if(self.is_connected):
            temp = json.dumps(cmd)+"\n"
            cmd_json = temp.encode('UTF-8')
            self.connection.sendall(cmd_json)
            result = self.reader.readline()
            if not result:
                raise ConnectionError("DSS server closed the connection")
            return json.loads(result)
        else:
            raise ConnectionError("Connection is not established")
            
