
#!/usr/bin/env python3
"""
Generic Modbus TCP Slave Simulator (zero-dependency, stdlib only)
Supports: FC01(read coils), FC02(read discrete inputs), FC03(read holding registers),
          FC04(read input registers), FC05(write single coil), FC06(write single register),
          FC15(write multiple coils), FC16(write multiple registers)
Config: YAML/JSON register map. Simulator thread for dynamic values.

MBAP Header: [TransactionID(2) ProtocolID(2) Length(2) UnitID(1)] + PDU
PDU: [FunctionCode(1) Data(n)]
"""
import struct, time, threading, logging, sys, os, json, random, math, socket

log = logging.getLogger("modbus_slave")

# ── Utility functions ──

def float_to_regs(val):
    """IEEE 754 float32 → (high_word, low_word) big-endian."""
    packed = struct.pack('>f', val)
    return struct.unpack('>HH', packed)

def regs_to_float(hi, lo):
    """(high_word, low_word) → float32."""
    return struct.unpack('>f', struct.pack('>HH', hi & 0xFFFF, lo & 0xFFFF))[0]

def int16_to_regs(val):
    """signed int16 → unsigned register word."""
    return [val & 0xFFFF]

def regs_to_int16(reg):
    """unsigned register → signed int16."""
    val = reg & 0xFFFF
    return val if val < 0x8000 else val - 0x10000

def int32_to_regs(val):
    """signed int32 → 2 registers (high, low)."""
    return [(val >> 16) & 0xFFFF, val & 0xFFFF]

def regs_to_int32(hi, lo):
    """2 registers → signed int32."""
    val = ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
    return val if val < 0x80000000 else val - 0x100000000


# ── Register Store ──

class ModbusRegisterStore:
    """Manages coils, discrete inputs, holding registers, input registers."""
    
    def __init__(self, config):
        self.coils = {}           # {addr: bool}
        self.discrete_inputs = {} # {addr: bool}
        self.holding_regs = {}    # {addr: int}
        self.input_regs = {}      # {addr: int}
        self._meta = {}           # {addr: {name, unit, noise, type, ...}}
        self._noise_addrs = set()
        self._sim_addrs = {}      # {addr: callable}
        
        self._load_config(config)
        self._start_simulation()
    
    def _load_config(self, config):
        """Load register map from dict config."""
        registers = config.get('registers', [])
        for reg in registers:
            addr = reg['address']
            name = reg.get('name', f'reg_{addr}')
            reg_type = reg.get('type', 'holding')
            value = reg.get('value', 0)
            noise = reg.get('noise', 0)
            datatype = reg.get('datatype', 'int16')
            unit = reg.get('unit', '')
            sim = reg.get('simulation')  # e.g. "sin" or "random_walk"
            
            meta = {'name': name, 'datatype': datatype, 'unit': unit, 'noise': noise, 'simulation': sim}
            self._meta[addr] = meta
            
            if noise > 0:
                self._noise_addrs.add(addr)
            
            # Write initial value
            if reg_type == 'coil':
                self.coils[addr] = bool(value)
            elif reg_type == 'discrete_input':
                self.discrete_inputs[addr] = bool(value)
            elif reg_type == 'holding':
                if datatype == 'float32':
                    hi, lo = float_to_regs(value)
                    self.holding_regs[addr] = hi
                    self.holding_regs[addr + 1] = lo
                elif datatype == 'int32':
                    hi, lo = int32_to_regs(int(value))
                    self.holding_regs[addr] = hi
                    self.holding_regs[addr + 1] = lo
                else:
                    self.holding_regs[addr] = int(value) & 0xFFFF
            elif reg_type == 'input_register':
                if datatype == 'float32':
                    hi, lo = float_to_regs(value)
                    self.input_regs[addr] = hi
                    self.input_regs[addr + 1] = lo
                elif datatype == 'int32':
                    hi, lo = int32_to_regs(int(value))
                    self.input_regs[addr] = hi
                    self.input_regs[addr + 1] = lo
                else:
                    self.input_regs[addr] = int(value) & 0xFFFF
        
        log.info(f"Loaded: {len(self.coils)} coils, {len(self.discrete_inputs)} discrete, "
                 f"{len(self.holding_regs)} holding, {len(self.input_regs)} input registers")
    
    def _start_simulation(self):
        """Background thread: add noise to registers with noise config."""
        threading.Thread(target=self._sim_loop, daemon=True, name="modbus-sim").start()
    
    def _sim_loop(self):
        t0 = time.time()
        while True:
            time.sleep(1)
            elapsed = time.time() - t0
            for addr in list(self._noise_addrs):
                meta = self._meta.get(addr, {})
                noise = meta.get('noise', 0)
                datatype = meta.get('datatype', 'int16')
                
                if datatype == 'float32':
                    # Get current float value
                    hi = self.holding_regs.get(addr, 0)
                    lo = self.holding_regs.get(addr + 1, 0)
                    cur = regs_to_float(hi, lo)
                    # Add random noise
                    cur += random.uniform(-noise, noise)
                    hi, lo = float_to_regs(cur)
                    self.holding_regs[addr] = hi
                    self.holding_regs[addr + 1] = lo
                elif datatype == 'int32':
                    cur = regs_to_int32(
                        self.holding_regs.get(addr, 0),
                        self.holding_regs.get(addr + 1, 0)
                    )
                    cur += int(random.uniform(-noise, noise))
                    hi, lo = int32_to_regs(cur)
                    self.holding_regs[addr] = hi
                    self.holding_regs[addr + 1] = lo
                else:  # int16
                    cur = regs_to_int16(self.holding_regs.get(addr, 0))
                    cur += int(random.uniform(-noise, noise))
                    self.holding_regs[addr] = cur & 0xFFFF
    
    def read_coils(self, start, count):
        result = []
        for i in range(count):
            result.append(1 if self.coils.get(start + i, False) else 0)
        return result
    
    def write_coil(self, addr, value):
        self.coils[addr] = bool(value)
    
    def write_coils(self, start, values):
        for i, v in enumerate(values):
            self.coils[start + i] = bool(v)
    
    def read_discrete_inputs(self, start, count):
        result = []
        for i in range(count):
            result.append(1 if self.discrete_inputs.get(start + i, False) else 0)
        return result
    
    def read_holding_regs(self, start, count):
        result = []
        for i in range(count):
            result.append(self.holding_regs.get(start + i, 0))
        return result
    
    def write_register(self, addr, value):
        self.holding_regs[addr] = value & 0xFFFF
    
    def write_registers(self, start, values):
        for i, v in enumerate(values):
            self.holding_regs[start + i] = v & 0xFFFF
    
    def read_input_regs(self, start, count):
        result = []
        for i in range(count):
            result.append(self.input_regs.get(start + i, 0))
        return result
    
    def dump_status(self):
        """Return human-readable status of all registers."""
        lines = []
        for addr in sorted(self._meta.keys()):
            meta = self._meta[addr]
            name = meta['name']
            dtype = meta['datatype']
            unit = meta['unit']
            if addr in self.coils:
                val = self.coils[addr]
                lines.append(f"  COIL[{addr}] {name} = {val}")
            elif addr in self.discrete_inputs:
                val = self.discrete_inputs[addr]
                lines.append(f"  DI[{addr}] {name} = {val}")
            elif addr in self.holding_regs:
                if dtype == 'float32':
                    hi = self.holding_regs.get(addr, 0)
                    lo = self.holding_regs.get(addr + 1, 0)
                    val = regs_to_float(hi, lo)
                    lines.append(f"  HR[{addr},{addr+1}] {name} = {val:.3f} {unit}")
                elif dtype == 'int32':
                    hi = self.holding_regs.get(addr, 0)
                    lo = self.holding_regs.get(addr + 1, 0)
                    val = regs_to_int32(hi, lo)
                    lines.append(f"  HR[{addr},{addr+1}] {name} = {val} {unit}")
                else:
                    val = regs_to_int16(self.holding_regs.get(addr, 0))
                    lines.append(f"  HR[{addr}] {name} = {val} {unit}")
            elif addr in self.input_regs:
                if dtype == 'float32':
                    hi = self.input_regs.get(addr, 0)
                    lo = self.input_regs.get(addr + 1, 0)
                    val = regs_to_float(hi, lo)
                    lines.append(f"  IR[{addr},{addr+1}] {name} = {val:.3f} {unit}")
                else:
                    val = regs_to_int16(self.input_regs.get(addr, 0))
                    lines.append(f"  IR[{addr}] {name} = {val} {unit}")
        return '\n'.join(lines)


# ── Modbus TCP Frame Handler ──

class ModbusFrameHandler:
    """Parses Modbus TCP frames and generates responses."""
    
    EXCEPTION_CODES = {
        0x01: "ILLEGAL_FUNCTION",
        0x02: "ILLEGAL_DATA_ADDRESS",
        0x03: "ILLEGAL_DATA_VALUE",
        0x04: "SLAVE_DEVICE_FAILURE",
    }
    
    def __init__(self, store: ModbusRegisterStore, unit_id=1):
        self.store = store
        self.unit_id = unit_id
    
    def handle(self, raw: bytes) -> bytes:
        """Process raw modbus TCP frame, return response MBAP+PDU."""
        if len(raw) < 8:
            return self._exception(raw, 0x04)  # min: 7B MBAP + 1B FC
        
        mbap = raw[:7]
        pdu = raw[7:]
        
        if len(pdu) < 1:
            return self._exception(mbap, 0x04)
        
        fc = pdu[0]
        
        # Verify unit ID
        if mbap[6] != self.unit_id:
            # Wrong unit ID - silently ignore in Modbus
            return b''
        
        try:
            if fc == 0x01:
                return self._handle_read_coils(mbap, pdu)
            elif fc == 0x02:
                return self._handle_read_discrete_inputs(mbap, pdu)
            elif fc == 0x03:
                return self._handle_read_holding_regs(mbap, pdu)
            elif fc == 0x04:
                return self._handle_read_input_regs(mbap, pdu)
            elif fc == 0x05:
                return self._handle_write_coil(mbap, pdu)
            elif fc == 0x06:
                return self._handle_write_register(mbap, pdu)
            elif fc == 0x0F:
                return self._handle_write_coils(mbap, pdu)
            elif fc == 0x10:
                return self._handle_write_registers(mbap, pdu)
            else:
                return self._exception(mbap, fc, 0x01)
        except Exception as e:
            log.error(f"Frame handling error: {e}", exc_info=True)
            return self._exception(mbap, fc, 0x04)
    
    def _exception(self, mbap_or_raw, fc, code=None):
        """Build exception response: FC | 0x80 + exception_code."""
        if isinstance(mbap_or_raw, bytes) and len(mbap_or_raw) >= 7:
            tid, pid, _, uid = struct.unpack('>HHHB', mbap_or_raw)
        else:
            tid = 0; pid = 0; uid = 0
        
        if code is None:
            code = 0x01
        if fc is None:
            fc = 0
        
        pdu = bytes([fc | 0x80, code])
        length = 2 + len(pdu)  # uid(1) + pdu
        mbap = struct.pack('>HHHB', tid, pid, length, uid)
        return mbap + pdu
    
    def _build_response(self, mbap, pdu_data):
        """Build MBAP + PDU response."""
        tid, pid, _, uid = struct.unpack('>HHHB', mbap)
        pdu_len = 1 + len(pdu_data)  # uid + pdu_body
        mbap = struct.pack('>HHHB', tid, pid, pdu_len, uid)
        return mbap + pdu_data
    
    def _coils_to_bytes(self, bit_list):
        """Pack bit list into Modbus bit format (1 byte per 8 bits)."""
        byte_count = (len(bit_list) + 7) // 8
        result = b''
        for i in range(byte_count):
            byte = 0
            for j in range(8):
                idx = i * 8 + j
                if idx < len(bit_list) and bit_list[idx]:
                    byte |= (1 << j)
            result += bytes([byte])
        return byte_count, result
    
    def _handle_read_coils(self, mbap, pdu):
        """FC01: Read Coils. PDU: FC(1) StartAddr(2) Quantity(2)."""
        if len(pdu) < 5:
            return self._exception(mbap, 0x01, 0x03)
        start = (pdu[1] << 8) | pdu[2]
        count = (pdu[3] << 8) | pdu[4]
        if count < 1 or count > 2000:
            return self._exception(mbap, 0x01, 0x03)
        
        bits = self.store.read_coils(start, count)
        byte_count, data = self._coils_to_bytes(bits)
        resp_pdu = bytes([0x01, byte_count]) + data
        return self._build_response(mbap, resp_pdu)
    
    def _handle_read_discrete_inputs(self, mbap, pdu):
        """FC02: Read Discrete Inputs. Same format as FC01."""
        if len(pdu) < 5:
            return self._exception(mbap, 0x02, 0x03)
        start = (pdu[1] << 8) | pdu[2]
        count = (pdu[3] << 8) | pdu[4]
        if count < 1 or count > 2000:
            return self._exception(mbap, 0x02, 0x03)
        
        bits = self.store.read_discrete_inputs(start, count)
        byte_count, data = self._coils_to_bytes(bits)
        resp_pdu = bytes([0x02, byte_count]) + data
        return self._build_response(mbap, resp_pdu)
    
    def _handle_read_holding_regs(self, mbap, pdu):
        """FC03: Read Holding Registers. PDU: FC(1) Start(2) Quantity(2)."""
        if len(pdu) < 5:
            return self._exception(mbap, 0x03, 0x03)
        start = (pdu[1] << 8) | pdu[2]
        count = (pdu[3] << 8) | pdu[4]
        if count < 1 or count > 125:
            return self._exception(mbap, 0x03, 0x03)
        
        regs = self.store.read_holding_regs(start, count)
        data = b''.join(struct.pack('>H', r) for r in regs)
        resp_pdu = bytes([0x03, count * 2]) + data
        return self._build_response(mbap, resp_pdu)
    
    def _handle_read_input_regs(self, mbap, pdu):
        """FC04: Read Input Registers."""
        if len(pdu) < 5:
            return self._exception(mbap, 0x04, 0x03)
        start = (pdu[1] << 8) | pdu[2]
        count = (pdu[3] << 8) | pdu[4]
        if count < 1 or count > 125:
            return self._exception(mbap, 0x04, 0x03)
        
        regs = self.store.read_input_regs(start, count)
        data = b''.join(struct.pack('>H', r) for r in regs)
        resp_pdu = bytes([0x04, count * 2]) + data
        return self._build_response(mbap, resp_pdu)
    
    def _handle_write_coil(self, mbap, pdu):
        """FC05: Write Single Coil. PDU: FC(1) Addr(2) Value(2)."""
        if len(pdu) < 5:
            return self._exception(mbap, 0x05, 0x03)
        addr = (pdu[1] << 8) | pdu[2]
        val = pdu[3]  # 0xFF00=ON, 0x0000=OFF
        on = (val == 0xFF)
        self.store.write_coil(addr, on)
        # Echo back
        return mbap + pdu
    
    def _handle_write_register(self, mbap, pdu):
        """FC06: Write Single Register. PDU: FC(1) Addr(2) Value(2)."""
        if len(pdu) < 5:
            return self._exception(mbap, 0x06, 0x03)
        addr = (pdu[1] << 8) | pdu[2]
        val = (pdu[3] << 8) | pdu[4]
        self.store.write_register(addr, val)
        return mbap + pdu
    
    def _handle_write_coils(self, mbap, pdu):
        """FC0F: Write Multiple Coils."""
        if len(pdu) < 6:
            return self._exception(mbap, 0x0F, 0x03)
        start = (pdu[1] << 8) | pdu[2]
        count = (pdu[3] << 8) | pdu[4]
        byte_count = pdu[5]
        data = pdu[6:6 + byte_count]
        
        bits = []
        for byte in data:
            for j in range(8):
                bits.append((byte >> j) & 1)
        bits = bits[:count]
        
        self.store.write_coils(start, bits)
        # Response: FC(1) Start(2) Quantity(2)
        resp_pdu = bytes([0x0F, start >> 8, start & 0xFF, count >> 8, count & 0xFF])
        return self._build_response(mbap, resp_pdu)
    
    def _handle_write_registers(self, mbap, pdu):
        """FC10: Write Multiple Registers."""
        if len(pdu) < 6:
            return self._exception(mbap, 0x10, 0x03)
        start = (pdu[1] << 8) | pdu[2]
        count = (pdu[3] << 8) | pdu[4]
        byte_count = pdu[5]
        data = pdu[6:6 + byte_count]
        
        regs = list(struct.unpack(f'>{count}H', data))
        self.store.write_registers(start, regs)
        
        resp_pdu = bytes([0x10, start >> 8, start & 0xFF, count >> 8, count & 0xFF])
        return self._build_response(mbap, resp_pdu)


# ── TCP Server ──

class ModbusTCPServer:
    """Simple multithreaded Modbus TCP server."""
    
    def __init__(self, host='0.0.0.0', port=5020, handler=None, store=None):
        self.host = host
        self.port = port
        self.handler = handler
        self.store = store
        self.running = False
        self._sock = None
    
    def start(self, blocking=False):
        """Start server. If blocking=True, blocks current thread."""
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((self.host, self.port))
        self._sock.listen(10)
        self._sock.settimeout(1.0)
        self.running = True
        
        log.info(f"Modbus TCP Server started on {self.host}:{self.port}")
        
        if blocking:
            self._run()
        else:
            threading.Thread(target=self._run, daemon=True, name="modbus-server").start()
    
    def _run(self):
        while self.running:
            try:
                conn, addr = self._sock.accept()
                threading.Thread(target=self._handle_client, args=(conn, addr), daemon=True).start()
            except socket.timeout:
                continue
            except Exception as e:
                if self.running:
                    log.error(f"Accept error: {e}")
    
    def _handle_client(self, conn, addr):
        try:
            conn.settimeout(30.0)
            while self.running:
                # Read MBAP header (7 bytes)
                header = b''
                while len(header) < 7:
                    chunk = conn.recv(7 - len(header))
                    if not chunk:
                        return
                    header += chunk
                
                tid, pid, length, uid = struct.unpack('>HHHB', header)
                remaining = length - 1  # minus uid byte
                
                pdu = b''
                while len(pdu) < remaining:
                    chunk = conn.recv(remaining - len(pdu))
                    if not chunk:
                        return
                    pdu += chunk
                
                raw = header + pdu
                response = self.handler.handle(raw)
                if response:
                    conn.sendall(response)
        except socket.timeout:
            pass
        except Exception as e:
            log.debug(f"Client {addr} disconnected: {e}")
        finally:
            try:
                conn.close()
            except:
                pass
    
    def stop(self):
        self.running = False
        if self._sock:
            try:
                self._sock.close()
            except:
                pass


# ── Default Config ──

DEFAULT_CONFIG = {
    "registers": [
        # Holding registers - device info
        {"address": 0, "name": "device_status", "type": "holding", "value": 1, "datatype": "int16", "unit": ""},
        {"address": 1, "name": "temperature", "type": "holding", "value": 25.0, "datatype": "float32", "unit": "°C", "noise": 0.5},
        {"address": 3, "name": "humidity", "type": "holding", "value": 60.0, "datatype": "float32", "unit": "%", "noise": 1.0},
        {"address": 5, "name": "power", "type": "holding", "value": 1500.0, "datatype": "float32", "unit": "W", "noise": 50.0},
        {"address": 7, "name": "energy_total", "type": "holding", "value": 123456, "datatype": "int32", "unit": "kWh"},
        {"address": 9, "name": "voltage", "type": "holding", "value": 220.0, "datatype": "float32", "unit": "V", "noise": 2.0},
        {"address": 11, "name": "current", "type": "holding", "value": 6.8, "datatype": "float32", "unit": "A", "noise": 0.3},
        {"address": 13, "name": "frequency", "type": "holding", "value": 50.0, "datatype": "float32", "unit": "Hz", "noise": 0.1},

        # Configurable setpoints
        {"address": 50, "name": "setpoint_temp", "type": "holding", "value": 30, "datatype": "int16", "unit": "°C"},
        {"address": 51, "name": "alarm_threshold", "type": "holding", "value": 80, "datatype": "int16", "unit": ""},
        {"address": 52, "name": "max_power", "type": "holding", "value": 5000.0, "datatype": "float32", "unit": "W"},

        # Coils
        {"address": 0, "name": "relay_1", "type": "coil", "value": False},
        {"address": 1, "name": "relay_2", "type": "coil", "value": False},
        {"address": 2, "name": "alarm_enable", "type": "coil", "value": True},

        # Discrete inputs
        {"address": 0, "name": "door_open", "type": "discrete_input", "value": False},
        {"address": 1, "name": "main_power_ok", "type": "discrete_input", "value": True},

        # Input registers (read-only)
        {"address": 0, "name": "firmware_version", "type": "input_register", "value": 130, "datatype": "int16", "unit": ""},
        {"address": 1, "name": "uptime_hours", "type": "input_register", "value": 8760, "datatype": "int32", "unit": "h"},
    ]
}


# ── CLI ──

def main():
    import argparse
    logging.basicConfig(level=logging.INFO, format='%(asctime)s [%(name)s] %(levelname)s: %(message)s')
    
    parser = argparse.ArgumentParser(description='Generic Modbus TCP Slave Simulator')
    parser.add_argument('--config', '-c', help='Path to config JSON/YAML file')
    parser.add_argument('--port', '-p', type=int, default=5020, help='TCP port (default: 5020)')
    parser.add_argument('--host', default='0.0.0.0', help='Bind address (default: 0.0.0.0)')
    parser.add_argument('--unit', type=int, default=1, help='Modbus unit ID (default: 1)')
    parser.add_argument('--dump', action='store_true', help='Dump register status and exit')
    parser.add_argument('--list-config', action='store_true', help='Print default config as JSON')
    args = parser.parse_args()
    
    # Load config
    if args.list_config:
        print(json.dumps(DEFAULT_CONFIG, indent=2, ensure_ascii=False))
        return
    
    if args.config:
        with open(args.config, 'r', encoding='utf-8') as f:
            if args.config.endswith('.yaml') or args.config.endswith('.yml'):
                import yaml
                config = yaml.safe_load(f)
            else:
                config = json.load(f)
    else:
        config = DEFAULT_CONFIG
    
    store = ModbusRegisterStore(config)
    
    if args.dump:
        print(store.dump_status())
        return
    
    handler = ModbusFrameHandler(store, unit_id=args.unit)
    server = ModbusTCPServer(host=args.host, port=args.port, handler=handler, store=store)
    
    print(f"""
╔══════════════════════════════════════════════════════╗
║   Generic Modbus TCP Slave Simulator v1.0            ║
║   Address: {args.host}:{args.port:<5}  Unit ID: {args.unit}          ║
║   Registers: {len(config.get('registers',[])):<4} configured                     ║
║   Press Ctrl+C to stop                               ║
╚══════════════════════════════════════════════════════╝
""")
    
    server.start(blocking=False)
    
    try:
        while True:
            time.sleep(5)
    except KeyboardInterrupt:
        print("\nShutting down...")
        server.stop()


if __name__ == '__main__':
    main()
