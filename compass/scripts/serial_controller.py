import serial
import serial.tools.list_ports
import threading
import re
import time

class SerialController:
    def __init__(self, baud_rate=115200):
        self.ser = None
        self.baud_rate = baud_rate
        self.running = False
        self.thread = None
        
        self.pattern = re.compile(r"(-?\d+),\s*(-?\d*\.?\d+),\s*(-?\d*\.?\d+),\s*(-?\d*\.?\d+)")
        self.done_pattern = re.compile(r"#\s*G1\s*DONE\.?", re.IGNORECASE)
        self.finish_window_steps = 10
        self.idle_finish_timeout_s = 0.8
        self.scan_timeout_s = 15.0

    @staticmethod
    def list_ports():
        """Повертає список доступних COM-портів"""
        return [port.device for port in serial.tools.list_ports.comports()]

    def connect(self, port):
        """Встановлює з'єднання з портом. Створює об'єкт Serial"""
        try:
            self.ser = serial.Serial(
                port=port,
                baudrate=self.baud_rate,
                timeout=0.1,
                write_timeout=1.0,
                dsrdtr=False
            )
            return True, f"Підключено до {port}"
        except Exception as e:
            return False, str(e)

    def disconnect(self):
        """Безпечно закриває порт та приєднує потік"""
        self.running = False
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        
        if self.ser and self.ser.is_open:
            self.ser.close()
            return "Порт закрито."
        return "Порт уже був закритий."

    def send_scan_command(self, steps):
        """Відправляє команду на рух G1 X..."""
        if self.ser and self.ser.is_open:
            command = f"G1 X{steps}\n"
            try:
                self.ser.write(command.encode())
                return True
            except serial.SerialTimeoutException:
                return False
        return False

    def send_raw_command(self, cmd_str):
        """Відправляє сиру (кастомну) команду на плату"""
        if self.ser and self.ser.is_open:
            if not cmd_str.endswith('\n'):
                cmd_str += '\n'
            try:
                self.ser.write(cmd_str.encode())
                return True
            except serial.SerialTimeoutException:
                return False
        return False

    def check_health(self):
        """Відправляє M99 для перевірки стану та очікує відповідь.
           Returns:
           status <bool> - result
           msg <string> - error message
           pol_data <list(int)> - health check poll (initial)
        """
        if not self.ser or not self.ser.is_open:
            return False, "Not connected", None
            
        self.stop_reading()
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass

        if not self.send_raw_command("M99\n"):
            return False, "Write timeout (wrong port?)", None
        
        start_ts = time.monotonic()
        poll_data = None
        status = False
        msg = "Timeout waiting for health check"
        
        while (time.monotonic() - start_ts) < 2.0:
            try:
                if self.ser.in_waiting:
                    line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                    if line.startswith("[HEALTH] POLL:"):
                        match = re.search(r"X=(-?\d+),\s*Y=(-?\d+),\s*Z=(-?\d+)", line)
                        if match:
                            poll_data = (int(match.group(1)), int(match.group(2)), int(match.group(3))) # health check poll (initial)
                    elif line.startswith("[HEALTH] PASS"):
                        status = True
                        msg = "PASS"
                        break
                    elif line.startswith("[HEALTH] FAIL"):
                        status = False
                        msg = line
                        break
            except Exception as e:
                return False, f"Port read error: {e}", None

        return status, msg, poll_data

    def stop_reading(self):
        """Приєднує поточний потік читання, якщо він є"""
        self.running = False
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=2.0)
            self.thread = None

    def prepare_scan(self):
        """Готує порт до нового скану: приєднує старий потік і чистить буфер"""
        self.stop_reading()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=2.0)
            self.thread = None
        if self.ser and self.ser.is_open:
            try:
                self.ser.reset_input_buffer()
            except Exception:
                pass

    def start_reading(self, target_steps, on_data_cb, on_finished_cb, on_error_cb):
        """
        Запускає фоновий потік читання даних. Передає колбеки та таргет. Сетить прапорець self.running
        """
        self.running = True
        self.thread = threading.Thread(
            target=self._reading_loop, 
            args=(target_steps, on_data_cb, on_finished_cb, on_error_cb),
            daemon=True
        )
        self.thread.start()

    def _reading_loop(self, target_steps, on_data_cb, on_finished_cb, on_error_cb):
        """main reading loop. 
        ...
        Time of the full scan is limited to scan_timeout_s seconds, 
        Calls hadle_incoming_data
        Implements exit on DONE command, step_window for exit, idle exit after not receiving packets for idle_finish_timeout_s seconds 
        Args:
            target_steps (int)
            on_data_cb (callback): hadle_incoming_data
            on_finished_cb (callback): self.scan_finished_flag = True
            on_error_cb (callback): lambda for printing 
        ...
        """
        try:
            got_any_packet = False
            last_packet_ts = time.monotonic()
            scan_start_ts = last_packet_ts
            
            while self.running:
                if not self.ser or not self.ser.is_open:
                    break

                if (time.monotonic() - scan_start_ts) > self.scan_timeout_s: # limits the full scan to 10 secs
                    on_error_cb(f"Scan timeout after {self.scan_timeout_s:.0f}s while waiting for stepper completion")
                    break
                
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if not line:
                    # Якщо рух уже майже завершився і потік даних затих — завершуємо скан.
                    if got_any_packet and (time.monotonic() - last_packet_ts) > self.idle_finish_timeout_s:
                        break
                    continue

                if self.done_pattern.search(line): # DONE command handling 
                    break
                
                match = self.pattern.search(line) # parsing data, updating last packet time 
                if match:
                    step = int(match.group(1))
                    x, y, z = float(match.group(2)), float(match.group(3)), float(match.group(4))
                    got_any_packet = True
                    last_packet_ts = time.monotonic()
                    
                    # Передаємо дані в callback
                    on_data_cb(step, x, y, z) #handle_incoming_data

                    # Однакова перевірка завершення для CW і CCW.
                    if abs(step - target_steps) <= self.finish_window_steps:
                        break
                            
            self.running = False
            on_finished_cb()
            
        except Exception as e:
            on_error_cb(f"Помилка читання: {e}")
        finally:
            self.running = False
            