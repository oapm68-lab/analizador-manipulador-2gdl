"""
Análisis Cinemático, Dinámico y Estructural de Manipulador Planar (2 GDL)
Herramienta de cálculo para selección de actuadores, reductores y perfiles estructurales.
Unidades: Sistema Internacional (SI) y equivalencia comercial (kgf·cm).
"""

from dataclasses import dataclass, asdict
from datetime import datetime
import csv
import json
import math
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from typing import Dict, List, Optional, Tuple


# Constantes físicas y propiedades de material (Aluminio 6061-T6)
GRAVEDAD = 9.80665              # m/s²
NM_A_KGF_CM = 10.19716213       # 1 N·m = 10.19716 kgf·cm
RPM_A_RAD_S = math.pi / 30.0
AL6061_E_PA = 68.9e9            # Módulo de Young (68.9 GPa)
AL6061_SY_MPA = 276.0           # Esfuerzo de fluencia (276 MPa)


# Paleta neutra tipo CAD / Ingeniería de escritorio
UI = {
    "fondo": "#eef1f5",
    "panel": "#ffffff",
    "cabecera": "#1f2937",
    "borde": "#cbd5e1",
    "texto": "#111827",
    "texto_sec": "#4b5563",
    "primario": "#1d4ed8",
    "primario_activo": "#1e40af",
    "secundario": "#e2e8f0",
    "ok": "#15803d",
    "alerta": "#b45309",
    "error": "#b91c1c",
    "canvas_bg": "#f8fafc",
    "grid": "#e2e8f0",
}


@dataclass
class Eslabon:
    """Parámetros geométricos, másicos y de sección transversal de un eslabón."""
    nombre: str
    longitud_m: float
    masa_kg: float
    factor_cg: float
    ancho_perfil_mm: float
    espesor_pared_mm: float

    def __post_init__(self) -> None:
        if self.longitud_m <= 0:
            raise ValueError(f"[{self.nombre}] La longitud debe ser mayor a 0 m.")
        if self.masa_kg <= 0:
            raise ValueError(f"[{self.nombre}] La masa debe ser mayor a 0 kg.")
        if not (0.05 <= self.factor_cg <= 1.0):
            raise ValueError(f"[{self.nombre}] El factor de centro de masa debe estar entre 0.05 y 1.0.")
        if self.ancho_perfil_mm <= 0 or self.espesor_pared_mm <= 0:
            raise ValueError(f"[{self.nombre}] Las dimensiones del perfil estructural deben ser positivas.")
        if 2.0 * self.espesor_pared_mm >= self.ancho_perfil_mm:
            raise ValueError(f"[{self.nombre}] El doble del espesor no puede superar el ancho del tubo.")

    @property
    def distancia_cg_m(self) -> float:
        return self.longitud_m * self.factor_cg

    @property
    def momento_inercia_area_m4(self) -> float:
        """Momento de inercia de área I para perfil tubular cuadrado hueco."""
        b = self.ancho_perfil_mm / 1000.0
        bi = (self.ancho_perfil_mm - 2.0 * self.espesor_pared_mm) / 1000.0
        return (b ** 4 - bi ** 4) / 12.0


@dataclass
class ParametrosTrayectoriaYTransmision:
    """Parámetros de carga, ciclo trapezoidal (1/3-1/3-1/3), transmisión y bus DC."""
    carga_util_kg: float
    desplazamiento_ciclo_deg: float
    tiempo_ciclo_s: float
    relacion_reduccion: float
    eficiencia_transmision: float
    inercia_rotor_kg_cm2: float
    voltaje_dc_v: float
    factor_seguridad: float

    def __post_init__(self) -> None:
        if self.carga_util_kg < 0:
            raise ValueError("La carga útil no puede ser negativa.")
        if self.desplazamiento_ciclo_deg <= 0:
            raise ValueError("El desplazamiento angular del ciclo debe ser mayor a 0°.")
        if self.tiempo_ciclo_s <= 0:
            raise ValueError("El tiempo de ciclo debe ser mayor a 0 s.")
        if self.relacion_reduccion < 1.0:
            raise ValueError("La relación de reducción debe ser mayor o igual a 1.0.")
        if not (0.10 <= self.eficiencia_transmision <= 1.0):
            raise ValueError("La eficiencia mecánica debe estar entre 0.10 y 1.00.")
        if self.inercia_rotor_kg_cm2 <= 0:
            raise ValueError("La inercia del rotor debe ser mayor a 0 kg·cm².")
        if self.voltaje_dc_v <= 0:
            raise ValueError("El voltaje del bus DC debe ser mayor a 0 V.")
        if self.factor_seguridad < 1.0:
            raise ValueError("El factor de seguridad debe ser mayor o igual a 1.0.")

    @property
    def velocidad_pico_rad_s(self) -> float:
        delta_rad = math.radians(self.desplazamiento_ciclo_deg)
        return (1.5 * delta_rad) / self.tiempo_ciclo_s

    @property
    def velocidad_pico_rpm(self) -> float:
        return self.velocidad_pico_rad_s / RPM_A_RAD_S

    @property
    def aceleracion_pico_rad_s2(self) -> float:
        delta_rad = math.radians(self.desplazamiento_ciclo_deg)
        return (4.5 * delta_rad) / (self.tiempo_ciclo_s ** 2)


@dataclass
class ResultadoArticulacion:
    """Resultados electromecánicos y de control por eje articular."""
    articulacion: str
    inercia_carga_kg_m2: float
    inercia_reflejada_kg_cm2: float
    relacion_inercia: float
    torque_estatico_max_nm: float
    torque_dinamico_nm: float
    torque_pico_diseno_nm: float
    torque_pico_kgf_cm: float
    torque_rms_nm: float
    torque_pose_nm: float
    torque_motor_pico_nm: float
    torque_motor_rms_nm: float
    velocidad_motor_rpm: float
    potencia_pico_w: float
    corriente_pico_a: float
    actuador_sugerido: str


@dataclass
class ResultadoEstructural:
    """Resultados de resistencia de materiales para el brazo principal (Eslabón 1)."""
    momento_flector_max_nm: float
    esfuerzo_flexion_mpa: float
    factor_seguridad_fluencia: float
    deflexion_punta_mm: float
    estado_estructural: str


class AnalizadorManipulador2GDL:
    """Motor de cálculo cinemático, dinámico, estructural y de selección de motores."""

    def __init__(
        self, e1: Eslabon, e2: Eslabon, op: ParametrosTrayectoriaYTransmision
    ) -> None:
        self.e1 = e1
        self.e2 = e2
        self.op = op

    @staticmethod
    def _clasificar_actuador(torque_pico_nm: float, torque_rms_nm: float) -> str:
        if torque_pico_nm <= 2.0:
            return "Servomotor digital de alto par o Motorreductor DC con encoder incremental"
        if torque_pico_nm <= 10.0:
            return "Motor a pasos NEMA 17/23 en lazo cerrado + Reductor planetario"
        if torque_pico_nm <= 45.0:
            return "Servomotor Brushless (BLDC) + Reductor planetario de bajo backlash"
        return "Servomotor industrial AC + Reductor armónico (Harmonic Drive)"

    def resolver_cinematica_inversa(
        self, x_m: float, y_m: float, codo_arriba: bool = False
    ) -> Optional[Tuple[float, float]]:
        """Calcula (theta1_deg, theta2_deg) para un punto objetivo (X, Y) en metros."""
        l1 = self.e1.longitud_m
        l2 = self.e2.longitud_m
        dist_sq = x_m ** 2 + y_m ** 2
        dist = math.sqrt(dist_sq)

        if dist > (l1 + l2) or dist < abs(l1 - l2) or dist == 0:
            return None

        cos_t2 = (dist_sq - l1 ** 2 - l2 ** 2) / (2.0 * l1 * l2)
        cos_t2 = max(-1.0, min(1.0, cos_t2))
        t2_rad = math.acos(cos_t2)
        if codo_arriba:
            t2_rad = -t2_rad

        k1 = l1 + l2 * math.cos(t2_rad)
        k2 = l2 * math.sin(t2_rad)
        t1_rad = math.atan2(y_m, x_m) - math.atan2(k2, k1)

        return round(math.degrees(t1_rad), 2), round(math.degrees(t2_rad), 2)

    def _evaluar_eje(
        self,
        nombre: str,
        inercia_kg_m2: float,
        t_est_max: float,
        t_pose: float,
    ) -> ResultadoArticulacion:
        alpha = self.op.aceleracion_pico_rad_s2
        omega = self.op.velocidad_pico_rad_s
        i_red = self.op.relacion_reduccion
        eta = self.op.eficiencia_transmision
        fs = self.op.factor_seguridad

        t_din = inercia_kg_m2 * alpha
        t_pico_diseno = (t_est_max + t_din) * fs
        t_pico_kgf_cm = t_pico_diseno * NM_A_KGF_CM

        # Torque RMS en perfil trapezoidal simétrico (1/3 aceleración, 1/3 crucero, 1/3 frenado)
        t_acel = t_est_max + t_din
        t_crucero = t_est_max
        t_freno = abs(t_est_max - t_din)
        t_rms_salida = math.sqrt((t_acel ** 2 + t_crucero ** 2 + t_freno ** 2) / 3.0)

        # Valores referidos al eje del motor
        t_motor_pico = t_pico_diseno / (i_red * eta)
        t_motor_rms = t_rms_salida / (i_red * eta)
        rpm_motor = self.op.velocidad_pico_rpm * i_red

        # Relación de inercia (Inertia Mismatch): J_carga_reflejada / J_rotor
        j_reflejada_kg_cm2 = (inercia_kg_m2 * 10000.0) / (i_red ** 2)
        ratio_inercia = j_reflejada_kg_cm2 / self.op.inercia_rotor_kg_cm2

        # Potencia mecánica pico y demanda de corriente en bus DC
        potencia_w = t_pico_diseno * omega
        corriente_a = (potencia_w / eta) / self.op.voltaje_dc_v

        return ResultadoArticulacion(
            articulacion=nombre,
            inercia_carga_kg_m2=round(inercia_kg_m2, 5),
            inercia_reflejada_kg_cm2=round(j_reflejada_kg_cm2, 3),
            relacion_inercia=round(ratio_inercia, 2),
            torque_estatico_max_nm=round(t_est_max, 3),
            torque_dinamico_nm=round(t_din, 3),
            torque_pico_diseno_nm=round(t_pico_diseno, 3),
            torque_pico_kgf_cm=round(t_pico_kgf_cm, 2),
            torque_rms_nm=round(t_rms_salida, 3),
            torque_pose_nm=round(abs(t_pose), 3),
            torque_motor_pico_nm=round(t_motor_pico, 4),
            torque_motor_rms_nm=round(t_motor_rms, 4),
            velocidad_motor_rpm=round(rpm_motor, 1),
            potencia_pico_w=round(potencia_w, 2),
            corriente_pico_a=round(corriente_a, 2),
            actuador_sugerido=self._clasificar_actuador(t_pico_diseno, t_rms_salida),
        )

    def calcular_actuadores(
        self, theta1_deg: float = 0.0, theta2_deg: float = 0.0
    ) -> Tuple[ResultadoArticulacion, ResultadoArticulacion]:
        l1, lc1, m1 = self.e1.longitud_m, self.e1.distancia_cg_m, self.e1.masa_kg
        l2, lc2, m2 = self.e2.longitud_m, self.e2.distancia_cg_m, self.e2.masa_kg
        mp = self.op.carga_util_kg
        alcance = l1 + l2

        t1_rad = math.radians(theta1_deg)
        t12_rad = math.radians(theta1_deg + theta2_deg)

        # Articulación 2 (Codo)
        t_est2_max = GRAVEDAD * (m2 * lc2 + mp * l2)
        t_pose2 = t_est2_max * math.cos(t12_rad)
        j2 = (1.0 / 12.0) * m2 * (l2 ** 2) + m2 * (lc2 ** 2) + mp * (l2 ** 2)
        res_codo = self._evaluar_eje("Eje 2 - Codo (Articulación Distal)", j2, t_est2_max, t_pose2)

        # Articulación 1 (Hombro / Base) con Teorema de Steiner
        t_est1_max = GRAVEDAD * (m1 * lc1 + m2 * (l1 + lc2) + mp * alcance)
        t_pose1 = GRAVEDAD * (
            m1 * lc1 * math.cos(t1_rad)
            + m2 * (l1 * math.cos(t1_rad) + lc2 * math.cos(t12_rad))
            + mp * (l1 * math.cos(t1_rad) + l2 * math.cos(t12_rad))
        )
        j1_e1 = (1.0 / 12.0) * m1 * (l1 ** 2) + m1 * (lc1 ** 2)
        j1_e2 = (1.0 / 12.0) * m2 * (l2 ** 2) + m2 * ((l1 + lc2) ** 2)
        j1_mp = mp * (alcance ** 2)
        j1_total = j1_e1 + j1_e2 + j1_mp
        res_hombro = self._evaluar_eje("Eje 1 - Hombro (Articulación Base)", j1_total, t_est1_max, t_pose1)

        return res_hombro, res_codo

    def calcular_estructura_eslabon_1(self) -> ResultadoEstructural:
        """Verifica esfuerzo por flexión y deflexión estática en el empotramiento del hombro."""
        l1, m1 = self.e1.longitud_m, self.e1.masa_kg
        l2, lc2, m2 = self.e2.longitud_m, self.e2.distancia_cg_m, self.e2.masa_kg
        mp = self.op.carga_util_kg

        # Cargas transmitidas al extremo del eslabón 1 en extensión horizontal
        f_punta_n = GRAVEDAD * (m2 + mp)
        m_codo_nm = GRAVEDAD * (m2 * lc2 + mp * l2)
        w1_n_m = (m1 * GRAVEDAD) / l1

        m_max_nm = (w1_n_m * (l1 ** 2)) / 2.0 + f_punta_n * l1 + m_codo_nm
        i_area = self.e1.momento_inercia_area_m4
        c_fibra = (self.e1.ancho_perfil_mm / 1000.0) / 2.0

        esfuerzo_pa = (m_max_nm * c_fibra) / i_area
        esfuerzo_mpa = esfuerzo_pa / 1e6
        fs_fluencia = AL6061_SY_MPA / max(esfuerzo_mpa, 1e-6)

        # Deflexión en el extremo de L1 (superposición: carga distribuida + fuerza puntual + par en punta)
        deflexion_m = (
            (w1_n_m * (l1 ** 4)) / (8.0 * AL6061_E_PA * i_area)
            + (f_punta_n * (l1 ** 3)) / (3.0 * AL6061_E_PA * i_area)
            + (m_codo_nm * (l1 ** 2)) / (2.0 * AL6061_E_PA * i_area)
        )
        deflexion_mm = deflexion_m * 1000.0

        if fs_fluencia >= 2.0 and deflexion_mm <= 1.0:
            estado = "APROBADO - Rigidez y resistencia óptimas para precisión mecánica."
        elif fs_fluencia >= 1.5:
            estado = "ACEPTABLE - Verificar deflexión en punta si se requiere alta repetibilidad."
        else:
            estado = "CRÍTICO - Incrementar sección o espesor del perfil estructural."

        return ResultadoEstructural(
            momento_flector_max_nm=round(m_max_nm, 3),
            esfuerzo_flexion_mpa=round(esfuerzo_mpa, 2),
            factor_seguridad_fluencia=round(fs_fluencia, 2),
            deflexion_punta_mm=round(deflexion_mm, 4),
            estado_estructural=estado,
        )

    def generar_barrido_angular(self) -> List[Dict[str, float]]:
        res_h, res_c = self.calcular_actuadores(0.0, 0.0)
        filas = []
        for ang in range(0, 95, 5):
            factor = math.cos(math.radians(ang))
            t_h = res_h.torque_estatico_max_nm * factor
            t_c = res_c.torque_estatico_max_nm * factor
            t_mot = (t_h * self.op.factor_seguridad) / (
                self.op.relacion_reduccion * self.op.eficiencia_transmision
            )
            corriente = (
                (t_h * self.op.factor_seguridad * self.op.velocidad_pico_rad_s)
                / self.op.eficiencia_transmision
            ) / self.op.voltaje_dc_v

            filas.append({
                "angulo_deg": float(ang),
                "torque_hombro_nm": round(t_h, 3),
                "torque_codo_nm": round(t_c, 3),
                "torque_motor_nm": round(t_mot, 4),
                "corriente_a": round(corriente, 2),
                "carga_pct": round(factor * 100.0, 1),
            })
        return filas


class AplicacionIngenieria2GDL(tk.Tk):
    """Interfaz gráfica de escritorio para análisis electromecánico y estructural."""

    PRESETS = {
        "Prototipo Didáctico (Aluminio 20x20x1.5 mm, 12V)": {
            "l1": 0.25, "m1": 0.35, "cg1": 0.50, "b1": 20.0, "e1": 1.5,
            "l2": 0.20, "m2": 0.25, "cg2": 0.50, "b2": 15.0, "e2": 1.5,
            "mp": 0.25, "d_ang": 90.0, "t_ciclo": 1.2,
            "red": 1.0, "efic": 0.90, "j_rot": 0.45, "volt": 12.0, "fs": 1.5,
        },
        "Cobot Ligero de Ensamble (Perfil 30x30x2.0 mm, 24V)": {
            "l1": 0.45, "m1": 1.60, "cg1": 0.48, "b1": 30.0, "e1": 2.0,
            "l2": 0.38, "m2": 1.10, "cg2": 0.46, "b2": 25.0, "e2": 2.0,
            "mp": 1.20, "d_ang": 90.0, "t_ciclo": 1.5,
            "red": 20.0, "efic": 0.86, "j_rot": 1.80, "volt": 24.0, "fs": 1.5,
        },
        "Manipulador Industrial Pick & Place (Perfil 50x50x3.0 mm, 48V)": {
            "l1": 0.65, "m1": 3.80, "cg1": 0.45, "b1": 50.0, "e1": 3.0,
            "l2": 0.55, "m2": 2.40, "cg2": 0.45, "b2": 40.0, "e2": 2.5,
            "mp": 3.50, "d_ang": 120.0, "t_ciclo": 1.4,
            "red": 30.0, "efic": 0.88, "j_rot": 4.20, "volt": 48.0, "fs": 1.6,
        },
    }

    def __init__(self) -> None:
        super().__init__()
        self.title("Dimensionamiento de Actuadores y Análisis Estructural - Manipulador 2 GDL")
        self.geometry("1260x730")
        self.minsize(1100, 660)
        self.configure(bg=UI["fondo"])

        self.entradas: Dict[str, tk.StringVar] = {}
        self.var_preset = tk.StringVar(value="Cobot Ligero de Ensamble (Perfil 30x30x2.0 mm, 24V)")
        self.var_theta1 = tk.DoubleVar(value=30.0)
        self.var_theta2 = tk.DoubleVar(value=-25.0)
        self.var_ik_x = tk.StringVar(value="0.60")
        self.var_ik_y = tk.StringVar(value="0.25")
        self.var_codo_arriba = tk.BooleanVar(value=False)
        self.var_estado = tk.StringVar(value="Sistema listo.")

        self.analizador: Optional[AnalizadorManipulador2GDL] = None
        self.res_actuadores: Optional[Tuple[ResultadoArticulacion, ResultadoArticulacion]] = None
        self.res_estructura: Optional[ResultadoEstructural] = None
        self.barrido: List[Dict[str, float]] = []
        self._geom_canvas: Tuple[float, float, float] = (200.0, 200.0, 200.0)

        self._configurar_estilos()
        self._construir_ui()
        self._cargar_preset(self.var_preset.get())

    def _configurar_estilos(self) -> None:
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("TNotebook", background=UI["fondo"], borderwidth=0)
        style.configure(
            "TNotebook.Tab",
            background="#dce3ec",
            foreground=UI["texto_sec"],
            padding=(12, 5),
            font=("Segoe UI", 9, "bold"),
        )
        style.map(
            "TNotebook.Tab",
            background=[("selected", UI["panel"])],
            foreground=[("selected", UI["primario"])],
        )
        style.configure(
            "Treeview",
            background=UI["panel"],
            foreground=UI["texto"],
            fieldbackground=UI["panel"],
            rowheight=23,
            font=("Consolas", 9),
        )
        style.configure(
            "Treeview.Heading",
            background="#e2e8f0",
            foreground=UI["texto"],
            font=("Segoe UI", 8, "bold"),
        )

    def _construir_ui(self) -> None:
        # Barra superior sobria
        header = tk.Frame(self, bg=UI["cabecera"], height=42, padx=14)
        header.pack(fill="x")
        header.pack_propagate(False)

        tk.Label(
            header,
            text="ANÁLISIS ELECTROMECÁNICO Y ESTRUCTURAL  |  MANIPULADOR PLANAR 2 GDL",
            bg=UI["cabecera"],
            fg="#f8fafc",
            font=("Segoe UI", 10, "bold"),
        ).pack(side="left", pady=10)

        # Barra de herramientas de archivo
        for texto, cmd in [
            ("Exportar .CSV", self.exportar_csv),
            ("Exportar .JSON", self.exportar_json),
            ("Memoria de Cálculo (.TXT)", self.exportar_txt),
        ]:
            tk.Button(
                header,
                text=texto,
                command=cmd,
                bg="#374151",
                fg="#f8fafc",
                activebackground="#4b5563",
                activeforeground="#ffffff",
                relief="flat",
                font=("Segoe UI", 8, "bold"),
                padx=10,
                pady=3,
                cursor="hand2",
            ).pack(side="right", padx=4, pady=7)

        # Cuerpo principal
        cuerpo = tk.Frame(self, bg=UI["fondo"], padx=10, pady=8)
        cuerpo.pack(fill="both", expand=True)
        cuerpo.columnconfigure(0, weight=0, minsize=395)
        cuerpo.columnconfigure(1, weight=1)
        cuerpo.rowconfigure(0, weight=1)

        self._construir_panel_parametros(cuerpo)
        self._construir_panel_resultados(cuerpo)

        # Barra de estado
        footer = tk.Frame(self, bg="#dce3ec", height=24, padx=12)
        footer.pack(fill="x", side="bottom")
        tk.Label(
            footer,
            textvariable=self.var_estado,
            bg="#dce3ec",
            fg=UI["texto_sec"],
            font=("Segoe UI", 8),
        ).pack(side="left", pady=2)

    def _construir_panel_parametros(self, parent: tk.Frame) -> None:
        panel = tk.Frame(
            parent,
            bg=UI["panel"],
            highlightbackground=UI["borde"],
            highlightthickness=1,
            padx=12,
            pady=8,
        )
        panel.grid(row=0, column=0, sticky="nsew", padx=(0, 10))

        tk.Label(
            panel,
            text="Configuración Base / Perfil de Carga",
            bg=UI["panel"],
            fg=UI["texto_sec"],
            font=("Segoe UI", 8, "bold"),
        ).pack(anchor="w")

        cb = ttk.Combobox(
            panel,
            textvariable=self.var_preset,
            values=list(self.PRESETS.keys()),
            state="readonly",
            font=("Segoe UI", 8),
        )
        cb.pack(fill="x", pady=(2, 6))
        cb.bind("<<ComboboxSelected>>", lambda _e: self._cargar_preset(self.var_preset.get()))

        # Bloques compactos de parámetros (2 columnas donde aplica para aprovechar altura)
        self._agregar_titulo_seccion(panel, "1. Eslabón 1 (Hombro -> Codo)")
        self._agregar_fila_doble(panel, [
            ("l1", "L₁ (m)"), ("m1", "m₁ (kg)"), ("cg1", "CG₁ (0-1)"),
        ])
        self._agregar_fila_doble(panel, [
            ("b1", "Perfil b₁ (mm)"), ("e1", "Espesor e₁ (mm)"),
        ])

        self._agregar_titulo_seccion(panel, "2. Eslabón 2 (Codo -> Efector)")
        self._agregar_fila_doble(panel, [
            ("l2", "L₂ (m)"), ("m2", "m₂ (kg)"), ("cg2", "CG₂ (0-1)"),
        ])
        self._agregar_fila_doble(panel, [
            ("b2", "Perfil b₂ (mm)"), ("e2", "Espesor e₂ (mm)"),
        ])

        self._agregar_titulo_seccion(panel, "3. Carga y Perfil Trapezoidal de Movimiento")
        self._agregar_fila_doble(panel, [
            ("mp", "Carga mₚ (kg)"), ("d_ang", "Giro Δθ (°)"), ("t_ciclo", "Tiempo T (s)"),
        ])

        self._agregar_titulo_seccion(panel, "4. Tren de Potencia, Inercia y Bus Eléctrico")
        self._agregar_fila_doble(panel, [
            ("red", "Reducción i:1"), ("efic", "Eficiencia η"), ("fs", "Factor Seg."),
        ])
        self._agregar_fila_doble(panel, [
            ("j_rot", "J_rotor (kg·cm²)"), ("volt", "Bus DC (V)"),
        ])

        # Botón de cálculo
        tk.Button(
            panel,
            text="CALCULAR Y ACTUALIZAR MODELO",
            command=self.ejecutar_calculo,
            bg=UI["primario"],
            fg="#ffffff",
            activebackground=UI["primario_activo"],
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            relief="flat",
            cursor="hand2",
            pady=7,
        ).pack(fill="x", pady=(10, 8))

        # Módulo de Cinemática Inversa (IK)
        ik_box = tk.Frame(
            panel,
            bg="#f8fafc",
            highlightbackground=UI["borde"],
            highlightthickness=1,
            padx=8,
            pady=6,
        )
        ik_box.pack(fill="x", pady=(2, 0))

        tk.Label(
            ik_box,
            text="Cinemática Inversa (Objetivo X, Y o clic en plano)",
            bg="#f8fafc",
            fg=UI["primario"],
            font=("Segoe UI", 8, "bold"),
        ).pack(anchor="w")

        fila_ik = tk.Frame(ik_box, bg="#f8fafc")
        fila_ik.pack(fill="x", pady=(4, 2))

        for lbl_txt, var_ik in [("X (m):", self.var_ik_x), ("Y (m):", self.var_ik_y)]:
            tk.Label(fila_ik, text=lbl_txt, bg="#f8fafc", fg=UI["texto"], font=("Segoe UI", 8)).pack(side="left")
            tk.Entry(
                fila_ik,
                textvariable=var_ik,
                width=7,
                justify="right",
                bg="#ffffff",
                relief="solid",
                bd=1,
                font=("Consolas", 8),
            ).pack(side="left", padx=(2, 8))

        tk.Checkbutton(
            fila_ik,
            text="Codo arriba",
            variable=self.var_codo_arriba,
            bg="#f8fafc",
            fg=UI["texto"],
            font=("Segoe UI", 8),
            command=self._resolver_ik_desde_inputs,
        ).pack(side="left")

        tk.Button(
            fila_ik,
            text="Resolver IK",
            command=self._resolver_ik_desde_inputs,
            bg=UI["secundario"],
            fg=UI["texto"],
            relief="flat",
            font=("Segoe UI", 8, "bold"),
            padx=8,
            cursor="hand2",
        ).pack(side="right")

    def _agregar_titulo_seccion(self, parent: tk.Frame, titulo: str) -> None:
        tk.Label(
            parent,
            text=titulo,
            bg=UI["panel"],
            fg=UI["primario"],
            font=("Segoe UI", 8, "bold"),
        ).pack(anchor="w", pady=(6, 2))

    def _agregar_fila_doble(self, parent: tk.Frame, campos: List[Tuple[str, str]]) -> None:
        fila = tk.Frame(parent, bg=UI["panel"])
        fila.pack(fill="x", pady=1)
        for idx, (clave, etiqueta) in enumerate(campos):
            fila.columnconfigure(idx, weight=1)
            celda = tk.Frame(fila, bg=UI["panel"])
            celda.grid(row=0, column=idx, sticky="ew", padx=(0 if idx == 0 else 4, 0))

            tk.Label(
                celda,
                text=etiqueta,
                bg=UI["panel"],
                fg=UI["texto_sec"],
                font=("Segoe UI", 7),
            ).pack(anchor="w")

            var = tk.StringVar()
            self.entradas[clave] = var
            entry = tk.Entry(
                celda,
                textvariable=var,
                justify="right",
                bg="#f8fafc",
                fg=UI["texto"],
                relief="solid",
                bd=1,
                font=("Consolas", 9),
            )
            entry.pack(fill="x")
            entry.bind("<Return>", lambda _e: self.ejecutar_calculo())

    def _construir_panel_resultados(self, parent: tk.Frame) -> None:
        derecho = tk.Frame(parent, bg=UI["fondo"])
        derecho.grid(row=0, column=1, sticky="nsew")
        derecho.rowconfigure(0, weight=1)
        derecho.rowconfigure(1, weight=1)
        derecho.columnconfigure(0, weight=1)

        # Panel superior: Plano cinemático + Control articular
        visor = tk.Frame(
            derecho,
            bg=UI["panel"],
            highlightbackground=UI["borde"],
            highlightthickness=1,
            padx=10,
            pady=8,
        )
        visor.grid(row=0, column=0, sticky="nsew", pady=(0, 8))
        visor.columnconfigure(0, weight=1)
        visor.columnconfigure(1, weight=0, minsize=250)
        visor.rowconfigure(1, weight=1)

        tk.Label(
            visor,
            text="Diagrama Cinemático y Espacio de Trabajo (Clic en el plano para fijar coordenada objetivo)",
            bg=UI["panel"],
            fg=UI["texto"],
            font=("Segoe UI", 8, "bold"),
        ).grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 4))

        self.canvas_robot = tk.Canvas(
            visor,
            bg=UI["canvas_bg"],
            highlightbackground=UI["borde"],
            highlightthickness=1,
            cursor="crosshair",
        )
        self.canvas_robot.grid(row=1, column=0, sticky="nsew", padx=(0, 10))
        self.canvas_robot.bind("<Configure>", lambda _e: self._dibujar_robot())
        self.canvas_robot.bind("<Button-1>", self._al_hacer_clic_canvas)

        # Panel lateral de telemetría de pose
        ctrl = tk.Frame(visor, bg="#f8fafc", highlightbackground=UI["borde"], highlightthickness=1, padx=10, pady=8)
        ctrl.grid(row=1, column=1, sticky="nsew")

        self.lbl_t1 = tk.Label(ctrl, text="θ₁ (Hombro): 30.0°", bg="#f8fafc", fg=UI["texto"], font=("Consolas", 8, "bold"))
        self.lbl_t1.pack(anchor="w")
        tk.Scale(
            ctrl, from_=-60, to=120, resolution=0.5, orient="horizontal",
            variable=self.var_theta1, command=lambda _v: self._al_mover_sliders(),
            bg="#f8fafc", troughcolor="#cbd5e1", highlightthickness=0, showvalue=False,
        ).pack(fill="x", pady=(1, 6))

        self.lbl_t2 = tk.Label(ctrl, text="θ₂ (Codo): -25.0°", bg="#f8fafc", fg=UI["texto"], font=("Consolas", 8, "bold"))
        self.lbl_t2.pack(anchor="w")
        tk.Scale(
            ctrl, from_=-150, to=150, resolution=0.5, orient="horizontal",
            variable=self.var_theta2, command=lambda _v: self._al_mover_sliders(),
            bg="#f8fafc", troughcolor="#cbd5e1", highlightthickness=0, showvalue=False,
        ).pack(fill="x", pady=(1, 6))

        tk.Button(
            ctrl,
            text="Evaluar Pose Crítica (0°, 0°)",
            command=self._fijar_pose_critica,
            bg=UI["secundario"],
            fg=UI["texto"],
            font=("Segoe UI", 8, "bold"),
            relief="flat",
            pady=3,
            cursor="hand2",
        ).pack(fill="x", pady=(0, 6))

        self.lbl_telemetria = tk.Label(
            ctrl,
            text="",
            justify="left",
            bg="#f8fafc",
            fg=UI["texto_sec"],
            font=("Consolas", 8),
        )
        self.lbl_telemetria.pack(anchor="w", fill="x")

        # Panel inferior: Pestañas de resultados de ingeniería
        tabs = ttk.Notebook(derecho)
        tabs.grid(row=1, column=0, sticky="nsew")

        t_act = tk.Frame(tabs, bg=UI["panel"], padx=10, pady=8)
        t_est = tk.Frame(tabs, bg=UI["panel"], padx=10, pady=8)
        t_graf = tk.Frame(tabs, bg=UI["panel"], padx=10, pady=8)
        t_tab = tk.Frame(tabs, bg=UI["panel"], padx=10, pady=8)

        tabs.add(t_act, text="1. Selección de Actuadores y Torque RMS")
        tabs.add(t_est, text="2. Verificación Estructural (Al 6061-T6)")
        tabs.add(t_graf, text="3. Curva de Torque Gravitacional")
        tabs.add(t_tab, text="4. Tabla de Barrido Angular")

        self._construir_tab_actuadores(t_act)
        self._construir_tab_estructura(t_est)
        self._construir_tab_grafica(t_graf)
        self._construir_tab_tabla(t_tab)

    def _construir_tab_actuadores(self, parent: tk.Frame) -> None:
        parent.columnconfigure((0, 1), weight=1)
        parent.rowconfigure(0, weight=1)
        self.cards_eje: List[Dict[str, tk.Label]] = []

        for i in range(2):
            card = tk.Frame(
                parent,
                bg="#f8fafc",
                highlightbackground=UI["borde"],
                highlightthickness=1,
                padx=12,
                pady=8,
            )
            card.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else 6, 6 if i == 0 else 0))

            lbl_tit = tk.Label(card, text="EJE", bg="#f8fafc", fg=UI["primario"], font=("Segoe UI", 9, "bold"))
            lbl_tit.pack(anchor="w")

            lbl_val = tk.Label(card, text="0.000 N·m", bg="#f8fafc", fg=UI["texto"], font=("Consolas", 11, "bold"))
            lbl_val.pack(anchor="w", pady=(2, 4))

            lbl_det = tk.Label(card, text="", justify="left", bg="#f8fafc", fg=UI["texto_sec"], font=("Consolas", 8))
            lbl_det.pack(anchor="w", fill="x")

            lbl_sug = tk.Label(
                card,
                text="",
                justify="left",
                wraplength=360,
                bg="#e0e7ff",
                fg="#1e3a8a",
                font=("Segoe UI", 8, "bold"),
                padx=6,
                pady=4,
            )
            lbl_sug.pack(anchor="w", fill="x", pady=(6, 0))

            self.cards_eje.append({"titulo": lbl_tit, "valor": lbl_val, "detalle": lbl_det, "sug": lbl_sug})

    def _construir_tab_estructura(self, parent: tk.Frame) -> None:
        self.lbl_resumen_estructural = tk.Label(
            parent,
            text="",
            justify="left",
            bg="#f8fafc",
            fg=UI["texto"],
            highlightbackground=UI["borde"],
            highlightthickness=1,
            font=("Consolas", 9),
            padx=14,
            pady=12,
        )
        self.lbl_resumen_estructural.pack(fill="both", expand=True)

    def _construir_tab_grafica(self, parent: tk.Frame) -> None:
        self.canvas_grafica = tk.Canvas(
            parent,
            bg=UI["canvas_bg"],
            highlightbackground=UI["borde"],
            highlightthickness=1,
        )
        self.canvas_grafica.pack(fill="both", expand=True)
        self.canvas_grafica.bind("<Configure>", lambda _e: self._dibujar_grafica())

    def _construir_tab_tabla(self, parent: tk.Frame) -> None:
        cols = ("ang", "th", "tc", "tmot", "corr", "pct")
        self.tabla = ttk.Treeview(parent, columns=cols, show="headings", height=7)
        headers = [
            ("ang", "Ángulo θ₁ (°)"),
            ("th", "Torque Est. Hombro (N·m)"),
            ("tc", "Torque Est. Codo (N·m)"),
            ("tmot", "Torque Eje Motor (N·m)"),
            ("corr", "Corriente Bus (A)"),
            ("pct", "Carga Estática (%)"),
        ]
        for cid, txt in headers:
            self.tabla.heading(cid, text=txt)
            self.tabla.column(cid, anchor="center", width=120)

        sb = ttk.Scrollbar(parent, orient="vertical", command=self.tabla.yview)
        self.tabla.configure(yscrollcommand=sb.set)
        self.tabla.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")

    def _cargar_preset(self, nombre: str) -> None:
        for k, v in self.PRESETS[nombre].items():
            self.entradas[k].set(str(v))
        self.ejecutar_calculo()

    def _fijar_pose_critica(self) -> None:
        self.var_theta1.set(0.0)
        self.var_theta2.set(0.0)
        self._al_mover_sliders()

    def _al_mover_sliders(self) -> None:
        t1 = self.var_theta1.get()
        t2 = self.var_theta2.get()
        self.lbl_t1.config(text=f"θ₁ (Hombro): {t1:>5.1f}°")
        self.lbl_t2.config(text=f"θ₂ (Codo):   {t2:>5.1f}°")

        if self.analizador:
            self.res_actuadores = self.analizador.calcular_actuadores(t1, t2)
            l1, l2 = self.analizador.e1.longitud_m, self.analizador.e2.longitud_m
            px = l1 * math.cos(math.radians(t1)) + l2 * math.cos(math.radians(t1 + t2))
            py = l1 * math.sin(math.radians(t1)) + l2 * math.sin(math.radians(t1 + t2))
            self.var_ik_x.set(f"{px:.3f}")
            self.var_ik_y.set(f"{py:.3f}")
            self._actualizar_vistas()

    def _resolver_ik_desde_inputs(self) -> None:
        if not self.analizador:
            return
        try:
            x_obj = float(self.var_ik_x.get().strip().replace(",", "."))
            y_obj = float(self.var_ik_y.get().strip().replace(",", "."))
        except ValueError:
            messagebox.showerror("Error de Entrada", "Las coordenadas X e Y deben ser valores numéricos en metros.")
            return

        sol = self.analizador.resolver_cinematica_inversa(x_obj, y_obj, self.var_codo_arriba.get())
        if sol is None:
            alcance = self.analizador.e1.longitud_m + self.analizador.e2.longitud_m
            messagebox.showwarning(
                "Punto Fuera de Espacio de Trabajo",
                f"La coordenada ({x_obj:.2f}, {y_obj:.2f}) m excede el alcance físico del manipulador (R_max = {alcance:.2f} m).",
            )
            return

        self.var_theta1.set(sol[0])
        self.var_theta2.set(sol[1])
        self._al_mover_sliders()

    def _al_hacer_clic_canvas(self, event: tk.Event) -> None:
        if not self.analizador:
            return
        ox, oy, escala = self._geom_canvas
        x_m = (event.x - ox) / escala
        y_m = (oy - event.y) / escala
        self.var_ik_x.set(f"{x_m:.3f}")
        self.var_ik_y.set(f"{y_m:.3f}")
        self._resolver_ik_desde_inputs()

    def ejecutar_calculo(self) -> None:
        try:
            v = {k: float(var.get().strip().replace(",", ".")) for k, var in self.entradas.items()}
            e1 = Eslabon("Eslabón 1", v["l1"], v["m1"], v["cg1"], v["b1"], v["e1"])
            e2 = Eslabon("Eslabón 2", v["l2"], v["m2"], v["cg2"], v["b2"], v["e2"])
            op = ParametrosTrayectoriaYTransmision(
                carga_util_kg=v["mp"],
                desplazamiento_ciclo_deg=v["d_ang"],
                tiempo_ciclo_s=v["t_ciclo"],
                relacion_reduccion=v["red"],
                eficiencia_transmision=v["efic"],
                inercia_rotor_kg_cm2=v["j_rot"],
                voltaje_dc_v=v["volt"],
                factor_seguridad=v["fs"],
            )

            self.analizador = AnalizadorManipulador2GDL(e1, e2, op)
            self.res_actuadores = self.analizador.calcular_actuadores(
                self.var_theta1.get(), self.var_theta2.get()
            )
            self.res_estructura = self.analizador.calcular_estructura_eslabon_1()
            self.barrido = self.analizador.generar_barrido_angular()

            self._actualizar_vistas()
            self.var_estado.set(
                f"Cálculo actualizado ({datetime.now().strftime('%H:%M:%S')})  |  "
                f"Perfil trapezoidal: ω_pico = {op.velocidad_pico_rpm:.1f} RPM, α_pico = {op.aceleracion_pico_rad_s2:.2f} rad/s²"
            )
        except ValueError as err:
            messagebox.showerror("Validación de Parámetros", str(err))
            self.var_estado.set(f"Error de validación: {err}")

    def _actualizar_vistas(self) -> None:
        if not self.analizador or not self.res_actuadores or not self.res_estructura:
            return

        res_h, res_c = self.res_actuadores
        op = self.analizador.op

        # Telemetría en vivo
        self.lbl_telemetria.config(
            text=(
                f"Perfil Trapezoidal:\n"
                f"  ω_pico = {op.velocidad_pico_rpm:.1f} RPM\n"
                f"  α_pico = {op.aceleracion_pico_rad_s2:.2f} rad/s²\n"
                f"Torque Estático en Pose:\n"
                f"  τ₁(θ) = {res_h.torque_pose_nm:.3f} N·m\n"
                f"  τ₂(θ) = {res_c.torque_pose_nm:.3f} N·m"
            )
        )

        # Tarjetas de actuadores
        for idx, r in enumerate((res_h, res_c)):
            c = self.cards_eje[idx]
            c["titulo"].config(text=r.articulacion)
            c["valor"].config(text=f"Pico: {r.torque_pico_diseno_nm:.3f} N·m ({r.torque_pico_kgf_cm:.1f} kgf·cm)")
            c["detalle"].config(
                text=(
                    f"Torque Estático / Dinámico: {r.torque_estatico_max_nm:.3f} / {r.torque_dinamico_nm:.3f} N·m\n"
                    f"Torque Térmico Continuo RMS: {r.torque_rms_nm:.3f} N·m (salida)\n"
                    f"Eje Motor (pre-reductor):   {r.torque_motor_pico_nm:.4f} N·m pico | {r.torque_motor_rms_nm:.4f} N·m RMS\n"
                    f"Relación de Inercia (J_L/J_m): {r.relacion_inercia:.2f}:1 ({r.inercia_reflejada_kg_cm2:.2f} kg·cm²)\n"
                    f"Potencia / Corriente Bus:   {r.potencia_pico_w:.1f} W  |  {r.corriente_pico_a:.2f} A @ {op.voltaje_dc_v:.0f}V"
                )
            )
            c["sug"].config(text=f"Selección recomendada: {r.actuador_sugerido}")

        # Pestaña estructural
        est = self.res_estructura
        e1 = self.analizador.e1
        self.lbl_resumen_estructural.config(
            text=(
                f"VERIFICACIÓN ESTRUCTURAL POR FLEXIÓN - ESLABÓN PRINCIPAL (ALUMINIO 6061-T6, Sy = {AL6061_SY_MPA:.0f} MPa)\n"
                f"{'-' * 88}\n"
                f"• Sección transversal:        Perfil tubular cuadrado {e1.ancho_perfil_mm:.1f} x {e1.ancho_perfil_mm:.1f} x {e1.espesor_pared_mm:.1f} mm\n"
                f"• Momento de inercia (I):     {e1.momento_inercia_area_m4 * 1e8:.4f} cm⁴\n"
                f"• Momento flector máximo:     {est.momento_flector_max_nm:.3f} N·m (en empotramiento del hombro a 0°)\n"
                f"• Esfuerzo máximo de flexión: {est.esfuerzo_flexion_mpa:.2f} MPa\n"
                f"• Factor de seguridad fluencia:{est.factor_seguridad_fluencia:.2f}x\n"
                f"• Deflexión estática en codo: {est.deflexion_punta_mm:.4f} mm\n\n"
                f"DICTAMEN TÉCNICO: {est.estado_estructural}"
            )
        )

        # Tabla
        for row in self.tabla.get_children():
            self.tabla.delete(row)
        for f in self.barrido:
            self.tabla.insert(
                "",
                "end",
                values=(
                    f"{f['angulo_deg']:.0f}°",
                    f"{f['torque_hombro_nm']:.3f}",
                    f"{f['torque_codo_nm']:.3f}",
                    f"{f['torque_motor_nm']:.4f}",
                    f"{f['corriente_a']:.2f}",
                    f"{f['carga_pct']:.1f}%",
                ),
            )

        self._dibujar_robot()
        self._dibujar_grafica()

    def _dibujar_robot(self) -> None:
        c = self.canvas_robot
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 50 or h < 50 or not self.analizador:
            return

        l1, l2 = self.analizador.e1.longitud_m, self.analizador.e2.longitud_m
        lc1, lc2 = self.analizador.e1.distancia_cg_m, self.analizador.e2.distancia_cg_m
        alcance = l1 + l2

        # Cuadrícula milimétrica de fondo
        for gx in range(0, w, 25):
            c.create_line(gx, 0, gx, h, fill=UI["grid"])
        for gy in range(0, h, 25):
            c.create_line(0, gy, w, gy, fill=UI["grid"])

        ox = w * 0.35
        oy = h * 0.62
        escala = min(w * 0.56, h * 0.54) / max(alcance, 0.01)
        self._geom_canvas = (ox, oy, escala)

        # Envolvente de alcance máximo y mínimo
        r_ext = alcance * escala
        r_int = abs(l1 - l2) * escala
        c.create_oval(ox - r_ext, oy - r_ext, ox + r_ext, oy + r_ext, outline="#94a3b8", dash=(4, 4))
        if r_int > 4:
            c.create_oval(ox - r_int, oy - r_int, ox + r_int, oy + r_int, outline="#cbd5e1", dash=(2, 4))

        # Ejes coordenados
        c.create_line(ox - 30, oy, ox + r_ext + 20, oy, fill="#64748b", arrow=tk.LAST)
        c.create_line(ox, oy + 30, ox, oy - r_ext - 15, fill="#64748b", arrow=tk.LAST)
        c.create_text(ox + r_ext + 12, oy + 10, text="X (m)", fill=UI["texto_sec"], font=("Consolas", 8))
        c.create_text(ox - 18, oy - r_ext - 8, text="Y (m)", fill=UI["texto_sec"], font=("Consolas", 8))

        t1 = math.radians(self.var_theta1.get())
        t12 = math.radians(self.var_theta1.get() + self.var_theta2.get())

        x1 = ox + l1 * escala * math.cos(t1)
        y1 = oy - l1 * escala * math.sin(t1)
        x2 = x1 + l2 * escala * math.cos(t12)
        y2 = y1 - l2 * escala * math.sin(t12)

        xcg1, ycg1 = ox + lc1 * escala * math.cos(t1), oy - lc1 * escala * math.sin(t1)
        xcg2, ycg2 = x1 + lc2 * escala * math.cos(t12), y1 - lc2 * escala * math.sin(t12)

        # Base fija
        c.create_polygon(ox - 20, oy + 20, ox + 20, oy + 20, ox + 10, oy, ox - 10, oy, fill="#475569", outline="#1e293b")

        # Eslabones
        c.create_line(ox, oy, x1, y1, fill="#1d4ed8", width=8, capstyle=tk.ROUND)
        c.create_line(x1, y1, x2, y2, fill="#0f766e", width=6, capstyle=tk.ROUND)

        # Vectores de peso
        for px_g, py_g, tag in [(xcg1, ycg1, "W₁"), (xcg2, ycg2, "W₂"), (x2, y2, "Wp")]:
            c.create_line(px_g, py_g, px_g, py_g + 24, fill="#b45309", width=2, arrow=tk.LAST)
            c.create_text(px_g + 12, py_g + 20, text=tag, fill="#b45309", font=("Consolas", 8, "bold"))

        # Nodos articulares
        c.create_oval(ox - 7, oy - 7, ox + 7, oy + 7, fill="#ffffff", outline="#1d4ed8", width=2)
        c.create_oval(x1 - 6, y1 - 6, x1 + 6, y1 + 6, fill="#ffffff", outline="#0f766e", width=2)
        c.create_rectangle(x2 - 6, y2 - 6, x2 + 6, y2 + 6, fill="#b91c1c", outline="#ffffff", width=1)

        c.create_text(
            10, 10, anchor="nw",
            text=f"R_max = {alcance:.2f} m | L₁ = {l1:.2f} m | L₂ = {l2:.2f} m",
            fill=UI["texto_sec"],
            font=("Consolas", 8),
        )

    def _dibujar_grafica(self) -> None:
        c = self.canvas_grafica
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 100 or h < 80 or not self.barrido:
            return

        mi, md, ms, minf = 60, 25, 20, 30
        ap, hp = w - mi - md, h - ms - minf
        max_t = max(max(p["torque_hombro_nm"] for p in self.barrido) * 1.15, 0.1)

        for i in range(5):
            y = ms + (hp * i / 4.0)
            c.create_line(mi, y, w - md, y, fill=UI["grid"])
            c.create_text(mi - 6, y, anchor="e", text=f"{max_t * (1.0 - i / 4.0):.2f}", fill=UI["texto_sec"], font=("Consolas", 8))

        for ang in range(0, 95, 15):
            x = mi + (ap * ang / 90.0)
            c.create_line(x, ms, x, h - minf, fill=UI["grid"])
            c.create_text(x, h - minf + 12, text=f"{ang}°", fill=UI["texto_sec"], font=("Consolas", 8))

        pts_h, pts_c = [], []
        for p in self.barrido:
            x = mi + (ap * p["angulo_deg"] / 90.0)
            pts_h.extend([x, ms + hp * (1.0 - p["torque_hombro_nm"] / max_t)])
            pts_c.extend([x, ms + hp * (1.0 - p["torque_codo_nm"] / max_t)])

        c.create_line(*pts_h, fill="#1d4ed8", width=2.5, smooth=True)
        c.create_line(*pts_c, fill="#0f766e", width=2.5, smooth=True)

        # Marcador vertical de θ₁ actual
        t1_clamped = max(0.0, min(90.0, self.var_theta1.get()))
        x_act = mi + (ap * t1_clamped / 90.0)
        c.create_line(x_act, ms, x_act, h - minf, fill="#b45309", dash=(3, 3))

        c.create_rectangle(w - 210, ms + 4, w - 30, ms + 44, fill="#ffffff", outline=UI["borde"])
        c.create_line(w - 200, ms + 16, w - 178, ms + 16, fill="#1d4ed8", width=2.5)
        c.create_text(w - 172, ms + 16, anchor="w", text="Torque Estático Hombro", fill=UI["texto"], font=("Segoe UI", 8))
        c.create_line(w - 200, ms + 32, w - 178, ms + 32, fill="#0f766e", width=2.5)
        c.create_text(w - 172, ms + 32, anchor="w", text="Torque Estático Codo", fill=UI["texto"], font=("Segoe UI", 8))

    def exportar_txt(self) -> None:
        if not self.analizador or not self.res_actuadores or not self.res_estructura:
            return
        ruta = filedialog.asksaveasfilename(
            defaultextension=".txt",
            filetypes=[("Archivo de Texto", "*.txt")],
            initialfile="memoria_calculo_manipulador_2gdl.txt",
        )
        if not ruta:
            return

        res_h, res_c = self.res_actuadores
        est = self.res_estructura
        with open(ruta, "w", encoding="utf-8") as f:
            f.write("MEMORIA DE CÁLCULO ELECTROMECÁNICA Y ESTRUCTURAL - MANIPULADOR 2 GDL\n")
            f.write(f"Fecha de emisión: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write("=" * 76 + "\n\n")
            f.write("1. DIMENSIONAMIENTO DE ACTUADORES Y TRANSMISIÓN\n")
            for r in (res_h, res_c):
                f.write(f"   [{r.articulacion}]\n")
                f.write(f"   - Inercia carga / reflejada: {r.inercia_carga_kg_m2} kg·m² / {r.inercia_reflejada_kg_cm2} kg·cm² (Ratio {r.relacion_inercia}:1)\n")
                f.write(f"   - Torque pico diseño salida: {r.torque_pico_diseno_nm} N·m ({r.torque_pico_kgf_cm} kgf·cm)\n")
                f.write(f"   - Torque continuo RMS:       {r.torque_rms_nm} N·m\n")
                f.write(f"   - Torque eje motor (pico/RMS): {r.torque_motor_pico_nm} / {r.torque_motor_rms_nm} N·m @ {r.velocidad_motor_rpm} RPM\n")
                f.write(f"   - Potencia / Corriente bus:  {r.potencia_pico_w} W / {r.corriente_pico_a} A\n")
                f.write(f"   - Actuador sugerido:         {r.actuador_sugerido}\n\n")
            f.write("2. VERIFICACIÓN ESTRUCTURAL (ALUMINIO 6061-T6)\n")
            f.write(f"   - Momento flector máximo:    {est.momento_flector_max_nm} N·m\n")
            f.write(f"   - Esfuerzo de flexión:       {est.esfuerzo_flexion_mpa} MPa (FS = {est.factor_seguridad_fluencia}x)\n")
            f.write(f"   - Deflexión en extremo L1:   {est.deflexion_punta_mm} mm\n")
            f.write(f"   - Dictamen:                  {est.estado_estructural}\n")
        self.var_estado.set(f"Memoria de cálculo exportada: {ruta}")

    def exportar_json(self) -> None:
        if not self.analizador or not self.res_actuadores or not self.res_estructura:
            return
        ruta = filedialog.asksaveasfilename(
            defaultextension=".json",
            filetypes=[("Archivo JSON", "*.json")],
            initialfile="datos_manipulador_2gdl.json",
        )
        if not ruta:
            return

        payload = {
            "fecha": datetime.now().isoformat(timespec="seconds"),
            "eslabon_1": asdict(self.analizador.e1),
            "eslabon_2": asdict(self.analizador.e2),
            "trayectoria_transmision": asdict(self.analizador.op),
            "actuadores": [asdict(self.res_actuadores[0]), asdict(self.res_actuadores[1])],
            "verificacion_estructural": asdict(self.res_estructura),
            "barrido_angular": self.barrido,
        }
        with open(ruta, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=4, ensure_ascii=False)
        self.var_estado.set(f"Archivo JSON exportado: {ruta}")

    def exportar_csv(self) -> None:
        if not self.barrido:
            return
        ruta = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("Archivo CSV", "*.csv")],
            initialfile="barrido_angular_2gdl.csv",
        )
        if not ruta:
            return

        with open(ruta, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(self.barrido[0].keys()))
            writer.writeheader()
            writer.writerows(self.barrido)
        self.var_estado.set(f"Tabla CSV exportada: {ruta}")


if __name__ == "__main__":
    app = AplicacionIngenieria2GDL()
    app.mainloop()
