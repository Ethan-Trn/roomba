import serial
from abc import ABC, abstractmethod

class SerialSource(ABC):
    default_port = ""
    default_baud = ""
    timeout = 1  # seconds a read waits
    def __init__(self,baud,port):
        #how fast it's communication
        self.baud = self.default_baud if baud is None else baud
        #the connection
        self.port = self.default_port if port is None else port
        #this is like the connection 
        self.serial = None
        pass
    def open(self):
        "open up the serial source"
        self.serial = serial.Serial(self.port,self.baud,timeout=self.timeout)
    @abstractmethod
    def read(self):
        "read the info coming from that serial source"
    def close(self):
        "close the serial source"
        if self.serial is not None:
            self.serial.close()
            self.serial = None
    def __enter__(self):
        self.open()
        return self
    def __exit__(self, exc_type, exc, tb):
        self.close()



