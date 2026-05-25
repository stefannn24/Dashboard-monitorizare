import serial
import time
import psutil
import GPUtil

# ==========================================
# CONFIGURARE HARDWARE
# ==========================================
SERIAL_PORT = 'COM10'
BAUD_RATE = 9600

def get_cpu_temp():
    """
    Extrage temperatura CPU. 
    Notă pentru Windows: psutil.sensors_temperatures() nu funcționează 
    întotdeauna nativ fără drepturi de admin sau unelte third-party (WMI).
    Dacă eșuează, returnăm o valoare simulată sau statică pentru a nu bloca dashboard-ul.
    """
    try:
        temps = psutil.sensors_temperatures()
        if not temps:
            return 50.0  # Valoare de siguranță/simulată pentru Windows
            
        # Pe Linux/Mac de obicei e 'coretemp' sau 'k10temp'
        for name, entries in temps.items():
            if entries:
                return float(entries[0].current)
        return 50.0
    except Exception:
        return 50.0

def get_cpu_usage():
    """Returnează utilizarea globală a procesorului în procente (0-100)"""
    return float(psutil.cpu_percent(interval=None))

def get_gpu_usage():
    """
    Returnează utilizarea plăcii video dedicate.
    GPUtil.getGPUs() returnează load ca fracție (0.0 - 1.0), 
    deci înmulțim cu 100 pentru procente.
    """
    try:
        gpus = GPUtil.getGPUs()
        if gpus:
            return float(gpus[0].load * 100.0)
        return 0.0  # Nicio placă video dedicată detectată
    except Exception:
        return 0.0

def get_battery():
    """Returnează bateria (0-100). Dacă e desktop, returnează 100."""
    try:
        batt = psutil.sensors_battery()
        if batt:
            return float(batt.percent)
        return 100.0
    except Exception:
        return 100.0

def main():
    print(f"[*] Incercare de conectare la {SERIAL_PORT} la {BAUD_RATE} baud...")
    
    try:
        # Timeout e esențial ca readline() să nu blocheze scriptul la infinit
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        print("[+] Conectat cu succes! Astept comenzi de la Arduino (Master)...")
    except serial.SerialException as e:
        print(f"[-] EROARE: Nu s-a putut deschide portul {SERIAL_PORT}.")
        print(f"Detalii: {e}")
        return

    # O primă apelare dummy pentru a stabiliza calculul de CPU usage (psutil are nevoie de ea)
    psutil.cpu_percent(interval=0.1)

    while True:
        try:
            if ser.in_waiting > 0:
                # Citim linia de la Arduino, o decodăm și îi ștergem \r\n de la final
                raw_line = ser.readline()
                request = raw_line.decode('utf-8', errors='ignore').strip()
                
                if request == "READY":
                    print("[INFO] Dashboard-ul s-a initializat si a anuntat READY!")
                    continue
                
                # Procesarea Protocolului prestabilit
                response_val = None
                
                if request == "GET CPU_TEMP":
                    response_val = get_cpu_temp()
                elif request == "GET CPU_USAGE":
                    response_val = get_cpu_usage()
                elif request == "GET GPU_USAGE":
                    response_val = get_gpu_usage()
                elif request == "GET BATTERY":
                    response_val = get_battery()
                
                # Trimiterea răspunsului
                if response_val is not None:
                    # Formatăm cu 1 zecimală și adăugăm '\n'
                    response_str = f"{response_val:.1f}\n"
                    ser.write(response_str.encode('utf-8'))
                    print(f"  [>] Trimis: {request.ljust(15)} -> {response_str.strip()}")
                else:
                    if request: # Ignoram pachetele goale/zgomotul
                        print(f"  [!] Comanda necunoscuta: '{request}'")
                        
        except Exception as e:
            print(f"[-] Eroare in bucla principala: {e}")
            time.sleep(2)

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\n[*] Script oprit manual (Ctrl+C).")