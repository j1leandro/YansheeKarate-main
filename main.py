import ctypes
import math
import os
import sys
import time
import cv2
import numpy as np
from smbus2 import SMBus
import RPi.GPIO as GPIO
import YanAPI
from movimentos import carregar_poses, sequencia_defesa
from processador import executar_sequencia_poses, resetar_robo, cumprimentar_oss

I2C_BUS = 1
OLED_ADDR = 0x3C
MPU_ADDR = 0x68
MODELO_OLED = "SSD1306"

LED_R = 6
LED_G = 13
LED_B = 16

KEY1 = 5
KEY2 = 4

LIMITE_INCLINACAO_GRAUS = 25.0
COOLDOWN_OSS_SEGUNDOS = 15.0

DARKNET_LIB = "./libdarknet.so"
YOLO_CFG = "cross-hands-yolov4-tiny.cfg"
YOLO_WEIGHTS = "cross-hands-yolov4-tiny.weights"
FACE_CASCADE = "haarcascade_frontalface_default.xml"
YOLO_CONF = 0.45


class BOX(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_float),
        ("y", ctypes.c_float),
        ("w", ctypes.c_float),
        ("h", ctypes.c_float),
    ]


class DETECTION(ctypes.Structure):
    _fields_ = [
        ("bbox", BOX),
        ("classes", ctypes.c_int),
        ("best_class_idx", ctypes.c_int),
        ("prob", ctypes.POINTER(ctypes.c_float)),
        ("mask", ctypes.POINTER(ctypes.c_float)),
        ("objectness", ctypes.c_float),
        ("sort_class", ctypes.c_int),
        ("uc", ctypes.POINTER(ctypes.c_float)),
        ("points", ctypes.c_int),
        ("embeddings", ctypes.POINTER(ctypes.c_float)),
        ("embedding_size", ctypes.c_int),
        ("sim", ctypes.c_float),
        ("track_id", ctypes.c_int),
    ]


class IMAGE(ctypes.Structure):
    _fields_ = [
        ("w", ctypes.c_int),
        ("h", ctypes.c_int),
        ("c", ctypes.c_int),
        ("data", ctypes.POINTER(ctypes.c_float)),
    ]


class TelaOLED(object):
    def __init__(self, modelo=MODELO_OLED):
        self.modelo = modelo
        self.deslocamento = 2 if modelo == "SH1106" else 0
        self.buffer = bytearray(128 * 8)
        self.bus = SMBus(I2C_BUS)
        self.expressao_atual = None
        self._inicializar()

    def _comando(self, comandos):
        for valor in comandos:
            self.bus.write_byte_data(OLED_ADDR, 0x00, valor)

    def _inicializar(self):
        comandos = [0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40]
        if self.modelo == "SSD1306":
            comandos += [0x8D, 0x14, 0x20, 0x02]
        else:
            comandos += [0xAD, 0x8B]
        comandos += [
            0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9,
            0xF1 if self.modelo == "SSD1306" else 0x22,
            0xDB, 0x40, 0xA4, 0xA6, 0xAF
        ]
        self._comando(comandos)
        time.sleep(0.1)

    def limpar(self):
        self.buffer = bytearray(128 * 8)

    def pixel(self, x, y, cor=1):
        if 0 <= x < 128 and 0 <= y < 64:
            idx = x + (y // 8) * 128
            if cor:
                self.buffer[idx] |= (1 << (y % 8))
            else:
                self.buffer[idx] &= ~(1 << (y % 8))

    def retangulo(self, x, y, w, h, cor=1):
        for px in range(x, x + w):
            for py in range(y, y + h):
                self.pixel(px, py, cor)

    def linha(self, x0, y0, x1, y1, espessura=1):
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        while True:
            self.retangulo(x0, y0, espessura, espessura, 1)
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy

    def atualizar(self):
        for pagina in range(8):
            self._comando([
                0xB0 + pagina,
                self.deslocamento & 0x0F,
                0x10 | (self.deslocamento >> 4)
            ])
            base = pagina * 128
            for inicio in range(0, 128, 16):
                dados = list(self.buffer[base + inicio:base + inicio + 16])
                self.bus.write_i2c_block_data(OLED_ADDR, 0x40, dados)

    def mostrar_rosto(self, expressao):
        if expressao == self.expressao_atual:
            return
        self.expressao_atual = expressao
        self.limpar()

        if expressao == "feliz":
            self.retangulo(34, 14, 14, 14)
            self.retangulo(80, 14, 14, 14)
            for x in range(42, 87):
                dx = (x - 64) / 22.0
                y = int(50 - (dx * dx) * 10)
                self.retangulo(x, y, 2, 3)

        elif expressao == "mal":
            self.linha(26, 12, 52, 22, 3)
            self.linha(102, 12, 76, 22, 3)
            self.retangulo(36, 22, 12, 10)
            self.retangulo(80, 22, 12, 10)
            self.linha(44, 48, 84, 48, 3)

        elif expressao == "kiai":
            self.linha(24, 10, 54, 22, 4)
            self.linha(104, 10, 74, 22, 4)
            self.retangulo(36, 22, 12, 8)
            self.retangulo(80, 22, 12, 8)
            self.retangulo(44, 38, 40, 20, 1)
            self.retangulo(50, 42, 28, 12, 0)

        elif expressao == "caindo":
            self.linha(30, 12, 46, 28, 3)
            self.linha(46, 12, 30, 28, 3)
            self.linha(82, 12, 98, 28, 3)
            self.linha(98, 12, 82, 28, 3)
            self.retangulo(52, 38, 24, 18, 1)
            self.retangulo(56, 42, 16, 10, 0)

        self.atualizar()

    def fechar(self):
        self.limpar()
        self.atualizar()
        self.bus.close()


class DetectorQueda(object):
    def __init__(self, limite_graus=LIMITE_INCLINACAO_GRAUS):
        self.limite_graus = limite_graus
        self.fonte = None
        self.bus = None
        self.base = None
        self.ultima_leitura = 0.0
        self.ultimo_pisca = 0.0
        self.led_pisca_on = False
        self.caindo = False
        self._detectar_sensor()

    def _assinado16(self, alto, baixo):
        val = (alto << 8) | baixo
        return val - 65536 if val >= 32768 else val

    def _ler_interno(self):
        try:
            res = YanAPI.get_sensors_gyro()
            if res.get("code") == 0 and res.get("data", {}).get("gyro"):
                g = res["data"]["gyro"][0]
                return (float(g["accel-x"]), float(g["accel-y"]), float(g["accel-z"]))
        except Exception:
            pass
        return None

    def _ler_mpu6500(self):
        try:
            dados = self.bus.read_i2c_block_data(MPU_ADDR, 0x3B, 6)
            ax = self._assinado16(dados[0], dados[1])
            ay = self._assinado16(dados[2], dados[3])
            az = self._assinado16(dados[4], dados[5])
            return (float(ax), float(ay), float(az))
        except Exception:
            return None

    def _detectar_sensor(self):
        if self._ler_interno() is not None:
            self.fonte = "interno"
            print("Detector de queda: acelerometro interno do Yanshee.", flush=True)
            return
        try:
            self.bus = SMBus(I2C_BUS)
            pwr = self.bus.read_byte_data(MPU_ADDR, 0x6B)
            if pwr & 0x40:
                self.bus.write_byte_data(MPU_ADDR, 0x6B, pwr & ~0x40)
                time.sleep(0.1)
            if self._ler_mpu6500() is not None:
                self.fonte = "mpu6500"
                print("Detector de queda: MPU6500 da placa de expansao.", flush=True)
        except Exception as erro:
            print("Aviso: nenhum acelerometro disponivel ({}).".format(erro), flush=True)

    def _ler_vetor(self):
        if self.fonte == "interno":
            return self._ler_interno()
        if self.fonte == "mpu6500":
            return self._ler_mpu6500()
        return None

    def calibrar_vertical(self):
        vetor = self._ler_vetor()
        if vetor is not None:
            self.base = vetor

    def verificar(self, tela=None):
        agora = time.monotonic()

        if self.caindo and (agora - self.ultimo_pisca) >= 0.12:
            self.ultimo_pisca = agora
            self.led_pisca_on = not self.led_pisca_on
            set_led(1 if self.led_pisca_on else 0, 0, 0)

        if self.base is None or self.fonte is None:
            return False
        if agora - self.ultima_leitura < 0.15:
            return self.caindo
        self.ultima_leitura = agora

        atual = self._ler_vetor()
        if atual is None:
            return self.caindo

        mod_base = math.sqrt(self.base[0]**2 + self.base[1]**2 + self.base[2]**2)
        mod_atual = math.sqrt(atual[0]**2 + atual[1]**2 + atual[2]**2)
        if mod_base == 0 or mod_atual == 0:
            return False

        cos_ang = (
            self.base[0] * atual[0] +
            self.base[1] * atual[1] +
            self.base[2] * atual[2]
        ) / (mod_base * mod_atual)
        cos_ang = max(-1.0, min(1.0, cos_ang))
        angulo = math.degrees(math.acos(cos_ang))

        estava_caindo = self.caindo
        self.caindo = angulo > self.limite_graus

        if self.caindo and not estava_caindo:
            print("ALERTA DE QUEDA! Inclinacao: {:.1f} graus".format(angulo), flush=True)
            if tela:
                tela.mostrar_rosto("caindo")
            set_led(1, 0, 0)
            YanAPI.set_robot_led("button", "red", "blink")
            YanAPI.set_robot_led("camera", "red", "blink")
        elif not self.caindo and estava_caindo:
            if tela:
                tela.mostrar_rosto("feliz")
            set_led(0, 1, 0)
            YanAPI.set_robot_led("button", "green", "on")
            YanAPI.set_robot_led("camera", "blue", "on")

        return self.caindo

    def fechar(self):
        if self.bus:
            self.bus.close()


class DetectorYOLO(object):
    def __init__(self, lib_path=DARKNET_LIB, cfg=YOLO_CFG, weights=YOLO_WEIGHTS, face_xml=FACE_CASCADE):
        self.ativo = False
        self.lib = None
        self.net = None
        self.net_w = 0
        self.net_h = 0
        self.darknet_img = None
        self.face_cascade = None
        self.cap = None

        if not os.path.exists(lib_path):
            print("Aviso YOLO: {} nao encontrado. Compile o darknet primeiro.".format(lib_path), flush=True)
            return
        if not (os.path.exists(cfg) and os.path.exists(weights)):
            print("Aviso YOLO: baixe {} e {} na pasta do projeto.".format(cfg, weights), flush=True)
            return

        self.lib = ctypes.CDLL(lib_path, ctypes.RTLD_GLOBAL)

        self.lib.load_network_custom.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int, ctypes.c_int]
        self.lib.load_network_custom.restype = ctypes.c_void_p

        self.lib.network_width.argtypes = [ctypes.c_void_p]
        self.lib.network_width.restype = ctypes.c_int

        self.lib.network_height.argtypes = [ctypes.c_void_p]
        self.lib.network_height.restype = ctypes.c_int

        self.lib.make_image.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int]
        self.lib.make_image.restype = IMAGE

        self.lib.copy_image_from_bytes.argtypes = [IMAGE, ctypes.c_char_p]

        self.lib.network_predict_image.argtypes = [ctypes.c_void_p, IMAGE]
        self.lib.network_predict_image.restype = ctypes.POINTER(ctypes.c_float)

        self.lib.get_network_boxes.argtypes = [
            ctypes.c_void_p, ctypes.c_int, ctypes.c_int,
            ctypes.c_float, ctypes.c_float,
            ctypes.POINTER(ctypes.c_int), ctypes.c_int,
            ctypes.POINTER(ctypes.c_int), ctypes.c_int
        ]
        self.lib.get_network_boxes.restype = ctypes.POINTER(DETECTION)

        self.lib.do_nms_sort.argtypes = [ctypes.POINTER(DETECTION), ctypes.c_int, ctypes.c_int, ctypes.c_float]
        self.lib.free_detections.argtypes = [ctypes.POINTER(DETECTION), ctypes.c_int]
        self.lib.free_image.argtypes = [IMAGE]

        print("[1/3] Carregando rede Darknet...", flush=True)
        self.net = self.lib.load_network_custom(cfg.encode("ascii"), weights.encode("ascii"), 0, 1)
        self.net_w = self.lib.network_width(self.net)
        self.net_h = self.lib.network_height(self.net)
        self.darknet_img = self.lib.make_image(self.net_w, self.net_h, 3)

        if os.path.exists(face_xml):
            self.face_cascade = cv2.CascadeClassifier(face_xml)
        else:
            print("Aviso: {} nao encontrado (deteccao de rosto desativada).".format(face_xml), flush=True)

        print("[2/3] Abrindo stream da camera...", flush=True)
        YanAPI.open_vision_stream("320x240")
        time.sleep(1.5)

        print("[3/3] Conectando OpenCV na camera...", flush=True)
        self.cap = cv2.VideoCapture("http://127.0.0.1:8000")
        if self.cap.isOpened():
            self.ativo = True
            print("YOLO (Darknet libdarknet.so {}x{}) inicializado com sucesso.".format(self.net_w, self.net_h), flush=True)
        else:
            print("Aviso YOLO: nao foi possivel abrir o stream da camera.", flush=True)

    def _classificar_joinha(self, roi):
        if roi is None or roi.size == 0 or roi.shape[0] < 20 or roi.shape[1] < 20:
            return None, 0.0, 0.0

        ycrcb = cv2.cvtColor(roi, cv2.COLOR_BGR2YCrCb)
        mascara = cv2.inRange(ycrcb, np.array([0, 133, 77]), np.array([255, 173, 127]))
        mascara = cv2.GaussianBlur(mascara, (5, 5), 0)

        res = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contornos = res[-2]
        if not contornos:
            return None, 0.0, 0.0

        maior = max(contornos, key=cv2.contourArea)
        if cv2.contourArea(maior) < 150:
            return None, 0.0, 0.0

        m = cv2.moments(maior)
        if m["m00"] == 0:
            return None, 0.0, 0.0

        cy = m["m01"] / m["m00"]
        ys = maior[:, 0, 1]
        y_topo = int(np.min(ys))
        y_base = int(np.max(ys))

        dist_topo = cy - y_topo
        dist_base = y_base - cy

        if dist_topo > dist_base * 1.20:
            return "thumbs_up", dist_topo, dist_base
        if dist_base > dist_topo * 1.20:
            return "thumbs_down", dist_topo, dist_base
        return "hand", dist_topo, dist_base

    def detectar(self):
        if not self.ativo:
            return []

        for _ in range(3):
            self.cap.grab()
        ok, frame = self.cap.read()
        if not ok or frame is None:
            print("[YOLO] Falha ao capturar frame da camera.", flush=True)
            return []

        altura, largura = frame.shape[:2]
        encontrados = set()

        # 1. Deteccao de mao com Darknet nativo (libdarknet.so)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        redim = cv2.resize(rgb, (self.net_w, self.net_h), interpolation=cv2.INTER_LINEAR)
        self.lib.copy_image_from_bytes(self.darknet_img, redim.tobytes())
        self.lib.network_predict_image(self.net, self.darknet_img)

        num = ctypes.c_int(0)
        dets = self.lib.get_network_boxes(
            self.net, largura, altura,
            ctypes.c_float(0.10), ctypes.c_float(0.5),
            None, 0, ctypes.byref(num), 0
        )
        total = num.value
        self.lib.do_nms_sort(dets, total, 1, ctypes.c_float(0.45))

        maior_conf_geral = 0.0
        melhor_conf = 0.0
        melhor_box = None

        for i in range(total):
            conf = float(dets[i].prob[0])
            if conf > maior_conf_geral:
                maior_conf_geral = conf
            if conf >= YOLO_CONF and conf > melhor_conf:
                b = dets[i].bbox
                x = max(0, int(b.x - b.w / 2.0))
                y = max(0, int(b.y - b.h / 2.0))
                w = min(int(b.w), largura - x)
                h = min(int(b.h), altura - y)
                melhor_conf = conf
                melhor_box = (x, y, w, h)

        self.lib.free_detections(dets, total)

        if melhor_box is not None:
            x, y, w, h = melhor_box
            roi = frame[y:y + h, x:x + w]
            gesto, d_topo, d_base = self._classificar_joinha(roi)
            print("[YOLO] Mao detectada! conf={:.2f} | topo={:.1f} base={:.1f} -> {}".format(
                melhor_conf, d_topo, d_base, gesto
            ), flush=True)
            if gesto:
                encontrados.add(gesto)
        else:
            print("[YOLO] Analisando... nenhuma mao (maior conf={:.2f}, minimo={:.2f})".format(
                maior_conf_geral, YOLO_CONF
            ), flush=True)

        # 2. Deteccao de rosto leve com Haar Cascade
        if self.face_cascade is not None:
            cinza = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            rostos = self.face_cascade.detectMultiScale(cinza, scaleFactor=1.2, minNeighbors=4, minSize=(40, 40))
            if len(rostos) > 0:
                print("[CAMERA] Rosto detectado ({})".format(len(rostos)), flush=True)
                encontrados.add("face")

        return list(encontrados)

    def fechar(self):
        if self.darknet_img is not None and self.lib is not None:
            self.lib.free_image(self.darknet_img)
        if self.cap:
            self.cap.release()
        if self.ativo:
            YanAPI.close_vision_stream()


def configurar_gpio():
    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BCM)
    for pino in (LED_R, LED_G, LED_B):
        GPIO.setup(pino, GPIO.OUT, initial=GPIO.LOW)
    for pino in (KEY1, KEY2):
        GPIO.setup(pino, GPIO.IN, pull_up_down=GPIO.PUD_UP)


def set_led(r, g, b):
    GPIO.output(LED_R, r)
    GPIO.output(LED_G, g)
    GPIO.output(LED_B, b)


def botao_pressionado(pino):
    if GPIO.input(pino) == GPIO.LOW:
        time.sleep(0.03)
        if GPIO.input(pino) == GPIO.LOW:
            while GPIO.input(pino) == GPIO.LOW:
                time.sleep(0.02)
            return True
    return False


def main():
    YanAPI.yan_api_init("127.0.0.1")

    if len(sys.argv) > 1 and sys.argv[1] == "gravar":
        import gravar_pose
        gravar_pose.main()
        return

    poses = carregar_poses()
    configurar_gpio()
    tela = TelaOLED()
    detector = DetectorQueda()
    yolo = DetectorYOLO()

    ultimo_yolo = 0.0
    ultimo_oss = 0.0

    def checar_queda():
        detector.verificar(tela)

    try:
        set_led(1, 0, 0)
        resetar_robo(tela)
        time.sleep(0.5)
        detector.calibrar_vertical()
        set_led(0, 1, 0)
        YanAPI.set_robot_led("button", "green", "on")
        print("Pronto! KEY1 = Defesa | KEY2 = Reset | YOLO = Joinha/Rosto | Ctrl+C = Sair", flush=True)

        while True:
            agora = time.monotonic()
            checar_queda()

            if botao_pressionado(KEY1):
                set_led(0, 0, 1)
                concluido = executar_sequencia_poses(
                    sequencia_defesa,
                    poses,
                    verificar_parada=lambda: botao_pressionado(KEY2),
                    tela=tela,
                    verificar_queda=checar_queda
                )
                if not concluido:
                    set_led(0, 1, 0)

            elif botao_pressionado(KEY2):
                set_led(1, 0, 0)
                resetar_robo(tela, poses, usar_intermediaria=True)
                set_led(0, 1, 0)

            elif yolo.ativo and not detector.caindo and (agora - ultimo_yolo) >= 0.8:
                ultimo_yolo = agora
                classes = yolo.detectar()

                if "thumbs_down" in classes:
                    print("YOLO: joinha para baixo! Executando ataque...", flush=True)
                    set_led(0, 0, 1)
                    concluido = executar_sequencia_poses(
                        sequencia_defesa,
                        poses,
                        verificar_parada=lambda: botao_pressionado(KEY2),
                        tela=tela,
                        verificar_queda=checar_queda
                    )
                    if concluido:
                        time.sleep(1.0)
                        set_led(1, 0, 0)
                        resetar_robo(tela, poses, usar_intermediaria=True)
                    set_led(0, 1, 0)

                elif "thumbs_up" in classes:
                    print("YOLO: joinha para cima! Cumprimentando...", flush=True)
                    set_led(0, 1, 1)
                    cumprimentar_oss(tela, poses)
                    ultimo_oss = time.monotonic()
                    set_led(0, 1, 0)

                elif "face" in classes and (agora - ultimo_oss) >= COOLDOWN_OSS_SEGUNDOS:
                    print("Rosto detectado! Cumprimentando...", flush=True)
                    set_led(0, 1, 1)
                    cumprimentar_oss(tela, poses)
                    ultimo_oss = time.monotonic()
                    set_led(0, 1, 0)

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nEncerrando...", flush=True)
    finally:
        yolo.fechar()
        detector.fechar()
        tela.fechar()
        set_led(0, 0, 0)
        GPIO.cleanup()


if __name__ == "__main__":
    main()