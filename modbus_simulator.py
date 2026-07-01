"""
Modbus Slave Simulator (RTU / TCP) mit grafischer Oberflaeche
================================================================

Simuliert ein Modbus-Geraet (z.B. Wechselrichter / Waermepumpe) als
Modbus-Slave. Holding-Register lassen sich manuell setzen oder per
Zufallsgenerator automatisch innerhalb eines Min/Max-Bereichs variieren.

WICHTIG zur pymodbus-Version:
    Ab pymodbus 3.13 wurde die klassische Server-Datastore-API
    (ModbusSlaveContext, ModbusServerContext mit setValues/getValues)
    entfernt und durch ein experimentelles SimData/SimDevice-System
    ersetzt ("experimental, not integrated into production" laut
    pymodbus-Doku). Dieses Skript nutzt bewusst die stabile klassische
    API und braucht daher eine aeltere 3.x-Version.

Voraussetzungen (vorher per pip installieren):
    pip install "pymodbus==3.8.3" pyserial

Start:
    python modbus_simulator.py

Hinweis zur Modbus-Adressierung:
    Register-Adressen sind 0-basiert aus Anwendersicht (Register "0" =
    das erste Register). Intern verschiebt pymodbus' ModbusSlaveContext
    Adressen um +1; das Skript setzt/liest Werte ausschliesslich ueber
    store.setValues()/getValues(), damit dieser Offset automatisch
    korrekt gehandhabt wird.
"""

import logging
import random
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, simpledialog

try:
    import serial.tools.list_ports
    HAVE_PYSERIAL = True
except ImportError:
    HAVE_PYSERIAL = False

try:
    from pymodbus.datastore import (
        ModbusSequentialDataBlock,
        ModbusSlaveContext,
        ModbusServerContext,
    )
    from pymodbus.server import StartSerialServer, StartTcpServer, ServerStop
except ImportError as exc:
    raise SystemExit(
        "pymodbus-Import fehlgeschlagen ({}).\n"
        "Dieses Skript braucht die klassische pymodbus-API (ModbusSlaveContext), "
        "die ab Version 3.13 entfernt wurde.\n"
        "Bitte eine kompatible Version installieren:\n"
        '    pip install "pymodbus==3.8.3" pyserial'.format(exc)
    )


class TkLogHandler(logging.Handler):
    """Leitet pymodbus-Log-Meldungen (z.B. empfangene/gesendete Frames) thread-sicher
    in das Tkinter-Log-Fenster der App weiter."""

    def __init__(self, app):
        super().__init__()
        self.app = app

    def emit(self, record):
        try:
            msg = self.format(record)
        except Exception:
            return
        # Tkinter ist nicht thread-sicher: Update ueber root.after in den Main-Thread holen
        self.app.root.after(0, self.app._log_raw, msg)


class Register:
    def __init__(self, address, name, value, minv, maxv, random_enabled):
        self.address = address
        self.name = name
        self.value = value
        self.minv = minv
        self.maxv = maxv
        self.random_enabled = random_enabled


class ModbusSimulatorApp:
    def __init__(self, root):
        self.root = root
        root.title("Modbus Slave Simulator")
        root.geometry("780x600")

        self.running = False
        self.context = None
        self.store = None
        self.registers = []

        self._build_ui()
        self._add_default_registers()

    # ------------------------------------------------------------------ UI

    def _build_ui(self):
        conn_frame = ttk.LabelFrame(self.root, text="Verbindung")
        conn_frame.pack(fill="x", padx=8, pady=6)

        self.mode_var = tk.StringVar(value="RTU")
        ttk.Label(conn_frame, text="Modus:").grid(row=0, column=0, sticky="w", padx=4, pady=4)
        mode_combo = ttk.Combobox(conn_frame, textvariable=self.mode_var,
                                   values=["RTU", "TCP"], width=8, state="readonly")
        mode_combo.grid(row=0, column=1, padx=4, pady=4)

        ttk.Label(conn_frame, text="COM-Port:").grid(row=0, column=2, sticky="w", padx=4)
        ports = [p.device for p in serial.tools.list_ports.comports()] if HAVE_PYSERIAL else []
        self.port_var = tk.StringVar(value=ports[0] if ports else "COM1")
        self.port_combo = ttk.Combobox(conn_frame, textvariable=self.port_var, values=ports, width=10)
        self.port_combo.grid(row=0, column=3, padx=4)

        ttk.Label(conn_frame, text="Baudrate:").grid(row=0, column=4, sticky="w", padx=4)
        self.baud_var = tk.StringVar(value="9600")
        ttk.Combobox(conn_frame, textvariable=self.baud_var, width=8,
                     values=["1200", "2400", "4800", "9600", "19200", "38400", "57600", "115200"]
                     ).grid(row=0, column=5, padx=4)

        ttk.Label(conn_frame, text="Parity:").grid(row=1, column=2, sticky="w", padx=4)
        self.parity_var = tk.StringVar(value="N")
        ttk.Combobox(conn_frame, textvariable=self.parity_var, values=["N", "E", "O"],
                     width=4, state="readonly").grid(row=1, column=3, padx=4, sticky="w")

        ttk.Label(conn_frame, text="Stopbits:").grid(row=1, column=4, sticky="w", padx=4)
        self.stopbits_var = tk.StringVar(value="1")
        ttk.Combobox(conn_frame, textvariable=self.stopbits_var, values=["1", "2"],
                     width=4, state="readonly").grid(row=1, column=5, padx=4, sticky="w")

        ttk.Label(conn_frame, text="TCP-Port:").grid(row=1, column=0, sticky="w", padx=4)
        self.tcp_port_var = tk.StringVar(value="502")
        ttk.Entry(conn_frame, textvariable=self.tcp_port_var, width=8).grid(row=1, column=1, padx=4)

        ttk.Label(conn_frame, text="Slave-ID:").grid(row=0, column=6, sticky="w", padx=4)
        self.slave_id_var = tk.StringVar(value="1")
        ttk.Entry(conn_frame, textvariable=self.slave_id_var, width=5).grid(row=0, column=7, padx=4)

        ttk.Label(conn_frame, text="Update-Intervall (s):").grid(row=1, column=6, sticky="w", padx=4)
        self.interval_var = tk.StringVar(value="2")
        ttk.Entry(conn_frame, textvariable=self.interval_var, width=5).grid(row=1, column=7, padx=4)

        btn_frame = ttk.Frame(self.root)
        btn_frame.pack(fill="x", padx=8, pady=4)
        self.start_btn = ttk.Button(btn_frame, text="Start", command=self.start_server)
        self.start_btn.pack(side="left", padx=4)
        self.stop_btn = ttk.Button(btn_frame, text="Stop", command=self.stop_server, state="disabled")
        self.stop_btn.pack(side="left", padx=4)
        self.status_label = ttk.Label(btn_frame, text="Status: gestoppt", foreground="red")
        self.status_label.pack(side="left", padx=12)

        reg_frame = ttk.LabelFrame(self.root, text="Holding-Register (Doppelklick: Wert=editieren, Zufall=umschalten)")
        reg_frame.pack(fill="both", expand=True, padx=8, pady=6)

        columns = ("address", "name", "value", "min", "max", "random")
        headings = {"address": "Adresse", "name": "Bezeichnung", "value": "Wert",
                    "min": "Min", "max": "Max", "random": "Zufall"}
        self.tree = ttk.Treeview(reg_frame, columns=columns, show="headings", height=10)
        for c in columns:
            self.tree.heading(c, text=headings[c])
            self.tree.column(c, width=110, anchor="center")
        self.tree.pack(fill="both", expand=True, side="left")
        self.tree.bind("<Double-1>", self._on_double_click)

        reg_btn_frame = ttk.Frame(reg_frame)
        reg_btn_frame.pack(side="right", fill="y", padx=4)
        ttk.Button(reg_btn_frame, text="Register hinzufuegen", command=self._add_register_dialog).pack(fill="x", pady=2)
        ttk.Button(reg_btn_frame, text="Register entfernen", command=self._remove_register).pack(fill="x", pady=2)

        log_frame = ttk.LabelFrame(self.root, text="Log")
        log_frame.pack(fill="both", expand=True, padx=8, pady=6)
        self.log_text = tk.Text(log_frame, height=8, state="disabled")
        self.log_text.pack(fill="both", expand=True)

    # ------------------------------------------------------------- Register

    def _add_default_registers(self):
        defaults = [
            (0, "Spannung (V x10)", 2300, 2000, 2500, True),
            (1, "Strom (A x10)", 50, 0, 200, True),
            (2, "Leistung (W)", 3000, 0, 5000, True),
            (3, "Frequenz (Hz x100)", 5000, 4900, 5100, True),
            (4, "Temperatur (C x10)", 350, 200, 600, True),
        ]
        for addr, name, val, mn, mx, rnd in defaults:
            self._add_register(addr, name, val, mn, mx, rnd)

    def _add_register(self, address, name, value, minv, maxv, random_enabled):
        reg = Register(address, name, value, minv, maxv, random_enabled)
        self.registers.append(reg)
        self.tree.insert("", "end", iid=str(address),
                          values=(address, name, value, minv, maxv, "Ja" if random_enabled else "Nein"))

    def _add_register_dialog(self):
        dialog = tk.Toplevel(self.root)
        dialog.title("Register hinzufuegen")
        dialog.geometry("300x280")

        labels = ["Adresse", "Bezeichnung", "Startwert", "Min", "Max"]
        defaults = ["0", "", "0", "0", "65535"]
        vars_ = {}
        for i, (lbl, dflt) in enumerate(zip(labels, defaults)):
            ttk.Label(dialog, text=lbl + ":").grid(row=i, column=0, sticky="w", padx=8, pady=6)
            var = tk.StringVar(value=dflt)
            ttk.Entry(dialog, textvariable=var).grid(row=i, column=1, padx=8, pady=6)
            vars_[lbl] = var

        random_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(dialog, text="Zufallswerte aktiv", variable=random_var).grid(
            row=len(labels), column=0, columnspan=2, pady=6)

        def submit():
            try:
                addr = int(vars_["Adresse"].get())
                name = vars_["Bezeichnung"].get()
                val = int(vars_["Startwert"].get())
                mn = int(vars_["Min"].get())
                mx = int(vars_["Max"].get())
            except ValueError:
                messagebox.showerror("Fehler", "Bitte gueltige Zahlen eingeben.")
                return
            if any(r.address == addr for r in self.registers):
                messagebox.showerror("Fehler", f"Adresse {addr} existiert bereits.")
                return
            self._add_register(addr, name, val, mn, mx, random_var.get())
            if self.running:
                messagebox.showinfo(
                    "Hinweis",
                    "Neues Register wurde hinzugefuegt. Fuer einen laufenden Server "
                    "bitte neu starten, damit es im Datenblock beruecksichtigt wird."
                )
            dialog.destroy()

        ttk.Button(dialog, text="Hinzufuegen", command=submit).grid(
            row=len(labels) + 1, column=0, columnspan=2, pady=10)

    def _remove_register(self):
        sel = self.tree.selection()
        if not sel:
            return
        addr = int(sel[0])
        self.registers = [r for r in self.registers if r.address != addr]
        self.tree.delete(sel[0])

    def _on_double_click(self, event):
        item = self.tree.identify_row(event.y)
        col = self.tree.identify_column(event.x)
        if not item:
            return
        addr = int(item)
        reg = next((r for r in self.registers if r.address == addr), None)
        if not reg:
            return
        if col == "#6":  # Zufall-Spalte
            reg.random_enabled = not reg.random_enabled
            self.tree.set(item, "random", "Ja" if reg.random_enabled else "Nein")
            self._log(f"Register {addr}: Zufall {'aktiviert' if reg.random_enabled else 'deaktiviert'}")
        elif col == "#3":  # Wert-Spalte
            new_val = simpledialog.askinteger(
                "Wert aendern", f"Neuer Wert fuer Register {addr} ({reg.name}):",
                initialvalue=reg.value, minvalue=0, maxvalue=65535)
            if new_val is not None:
                reg.value = new_val
                self.tree.set(item, "value", new_val)
                if self.running:
                    self._sync_register_to_context(reg)
                self._log(f"Register {addr} manuell auf {new_val} gesetzt")

    # --------------------------------------------------------------- Server

    def _log(self, msg):
        # kann aus einem Hintergrundthread aufgerufen werden -> ueber root.after absichern
        self.root.after(0, self._log_raw, f"[{time.strftime('%H:%M:%S')}] {msg}")

    def _log_raw(self, line):
        self.log_text.config(state="normal")
        self.log_text.insert("end", line + "\n")
        self.log_text.see("end")
        self.log_text.config(state="disabled")

    def _setup_pymodbus_logging(self):
        """Hängt alle internen pymodbus-Meldungen (gesendete/empfangene Frames,
        Fehler, etc.) ins Log-Fenster, damit man sieht, ob am seriellen Port
        ueberhaupt etwas ankommt."""
        if getattr(self, "_pymodbus_logging_ready", False):
            return
        handler = TkLogHandler(self)
        handler.setFormatter(logging.Formatter("[%(asctime)s] PYMODBUS %(levelname)s: %(message)s",
                                                datefmt="%H:%M:%S"))
        logger = logging.getLogger("pymodbus")
        logger.addHandler(handler)
        logger.setLevel(logging.DEBUG)
        self._pymodbus_logging_ready = True

    def _build_context(self):
        max_addr = max((r.address for r in self.registers), default=0)
        # +2 Puffer: ModbusSlaveContext verschiebt Adressen intern um +1
        block = ModbusSequentialDataBlock(0, [0] * (max_addr + 2))
        self.store = ModbusSlaveContext(hr=block)
        # Initialwerte ausschliesslich ueber setValues setzen, damit der
        # interne +1-Offset von ModbusSlaveContext korrekt mitgerechnet wird.
        for r in self.registers:
            self.store.setValues(3, r.address, [r.value])
        slave_id = int(self.slave_id_var.get())
        self.context = ModbusServerContext(slaves={slave_id: self.store}, single=False)

    def _sync_register_to_context(self, reg):
        if self.store:
            self.store.setValues(3, reg.address, [reg.value])  # fx 3 = Holding Register

    def start_server(self):
        if self.running:
            return
        if not self.registers:
            messagebox.showerror("Fehler", "Mindestens ein Register anlegen.")
            return
        try:
            self._build_context()
        except Exception as e:
            messagebox.showerror("Fehler", str(e))
            return

        self._setup_pymodbus_logging()

        mode = self.mode_var.get()
        self.running = True
        self.start_btn.config(state="disabled")
        self.stop_btn.config(state="normal")
        self.status_label.config(text="Status: laeuft", foreground="green")

        target = self._run_rtu_server if mode == "RTU" else self._run_tcp_server
        threading.Thread(target=target, daemon=True).start()
        threading.Thread(target=self._simulation_loop, daemon=True).start()

        self._log(f"Server gestartet im {mode}-Modus")

    def _run_rtu_server(self):
        try:
            StartSerialServer(
                context=self.context,
                port=self.port_var.get(),
                baudrate=int(self.baud_var.get()),
                parity=self.parity_var.get(),
                stopbits=int(self.stopbits_var.get()),
                bytesize=8,
                # framer wird nicht angegeben: Default ist bereits FramerType.RTU
            )
        except Exception as e:
            self._log(f"Serverfehler (RTU): {e}")
            self.running = False

    def _run_tcp_server(self):
        try:
            StartTcpServer(context=self.context, address=("0.0.0.0", int(self.tcp_port_var.get())))
        except Exception as e:
            self._log(f"Serverfehler (TCP): {e}")
            self.running = False

    def _simulation_loop(self):
        # Hinweis zu Schreibzugriffen (FC6 "Write Single Register" / FC16
        # "Write Multiple Registers"): pymodbus' klassische Server-API
        # behandelt diese automatisch ueber denselben Holding-Register-
        # Datenblock (hr), den auch FC3 (Read) nutzt -- ein externer Write
        # (z.B. von Node-RED) landet also direkt im Datastore, OHNE dass
        # dafuer zusaetzlicher Code noetig ist. Diese Schleife liest den
        # Datastore deshalb fuer nicht-zufallsgesteuerte Register aktiv
        # zurueck, damit (a) extern geschriebene Werte in der GUI sichtbar
        # werden und (b) sie nicht versehentlich durch die Zufallslogik
        # ueberschrieben werden. Fuer ein Register, das per Node-RED
        # beschrieben werden soll, "Zufall" daher deaktiviert lassen.
        while self.running:
            try:
                interval = max(0.2, float(self.interval_var.get()))
            except ValueError:
                interval = 2.0
            for reg in self.registers:
                if reg.random_enabled:
                    reg.value = random.randint(reg.minv, reg.maxv)
                    self._sync_register_to_context(reg)
                    self.root.after(0, self._update_tree_value, reg)
                else:
                    try:
                        current = self.store.getValues(3, reg.address, count=1)[0]
                    except Exception:
                        current = None
                    if current is not None and current != reg.value:
                        reg.value = current
                        self.root.after(0, self._update_tree_value, reg)
                        self._log(f"Register {reg.address} extern beschrieben (z.B. FC6/FC16): neuer Wert {current}")
            time.sleep(interval)

    def _update_tree_value(self, reg):
        try:
            self.tree.set(str(reg.address), "value", reg.value)
        except Exception:
            pass

    def stop_server(self):
        if not self.running:
            return
        self.running = False  # beendet die Zufalls-Simulationsschleife

        try:
            ServerStop()  # beendet den laufenden Modbus-Server wirklich (Port/Socket wird freigegeben)
            self._log("Server gestoppt, Port/Socket freigegeben.")
        except RuntimeError as e:
            self._log(f"Hinweis beim Stoppen: {e}")
        except Exception as e:
            self._log(f"Fehler beim Stoppen: {e}")

        self.start_btn.config(state="normal")
        self.stop_btn.config(state="disabled")
        self.status_label.config(text="Status: gestoppt", foreground="red")


if __name__ == "__main__":
    if not HAVE_PYSERIAL:
        print("Warnung: pyserial nicht gefunden. 'pip install pyserial' fuer RTU-Modus.")
    root = tk.Tk()
    app = ModbusSimulatorApp(root)
    root.mainloop()
