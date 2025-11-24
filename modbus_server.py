from pymodbus.server.sync import StartTcpServer
from pymodbus.device import ModbusDeviceIdentification
from pymodbus.datastore import ModbusSlaveContext, ModbusServerContext

store = ModbusSlaveContext()
context = ModbusServerContext(slaves=store, single=True)

identity = ModbusDeviceIdentification()
identity.VendorName = 'Caio'

if __name__ == '__main__':
    StartTcpServer(context, identity=identity, address=("0.0.0.0", 5020))
