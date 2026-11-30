import time
import YanAPI

TODOS_SERVOS = [
    "RightHipLR", "RightHipFB", "RightKneeFlex", "RightAnkleFB", "RightAnkleUD",
    "LeftHipLR", "LeftHipFB", "LeftKneeFlex", "LeftAnkleFB", "LeftAnkleUD",
    "RightShoulderRoll", "RightShoulderFlex", "RightElbowFlex",
    "LeftShoulderRoll", "LeftShoulderFlex", "LeftElbowFlex",
    "NeckLR"
]

_pose_reset = None


def interpolar_pose(origem, destino, fator):
    pose_meio = {}
    for servo, angulo_final in destino.items():
        angulo_inicial = origem.get(servo, angulo_final)
        pose_meio[servo] = int(round(angulo_inicial + (angulo_final - angulo_inicial) * fator))
    return pose_meio


def aguardar(segundos, verificar_parada=None, verificar_queda=None):
    fim = time.monotonic() + segundos
    while time.monotonic() < fim:
        if verificar_queda:
            verificar_queda()
        if verificar_parada and verificar_parada():
            return True
        time.sleep(0.02)
    return False


def cumprimentar_oss(tela=None):
    print("Cumprimentando com Oss!")
    if tela:
        tela.mostrar_rosto("feliz")
    YanAPI.start_voice_tts(tts="Oss!", interrupt=True)
    YanAPI.sync_play_motion(name="bow", speed="normal", repeat=1)
    time.sleep(0.3)
    # Retorna para a postura inicial com bracos levemente curvados
    if _pose_reset is not None:
        YanAPI.sync_set_servo_rotate(_pose_reset, runtime=1000)
    else:
        YanAPI.sync_play_motion(name="Reset", speed="slow")


def resetar_robo(tela=None, poses=None, usar_intermediaria=False):
    global _pose_reset
    if tela:
        tela.mostrar_rosto("feliz")

    YanAPI.stop_voice_tts()
    YanAPI.stop_play_motion()

    if usar_intermediaria and poses and "gedan_barai_return" in poses:
        print("Retornando: executando gedan_barai_return...")
        YanAPI.sync_set_servo_rotate(poses["gedan_barai_return"], runtime=1200)
        time.sleep(0.3)

    if _pose_reset is not None:
        YanAPI.sync_set_servo_rotate(_pose_reset, runtime=1500)
        time.sleep(0.2)
        YanAPI.sync_play_motion(name="Reset", speed="very slow")
    else:
        YanAPI.sync_play_motion(name="Reset", speed="very slow")
        time.sleep(0.3)
        res = YanAPI.get_servos_angles(TODOS_SERVOS)
        if res.get("code") == 0:
            _pose_reset = res["data"]


def executar_sequencia_poses(sequencia, poses, verificar_parada=None, tela=None, verificar_queda=None):
    for passo in sequencia:
        nome = passo["nome"]
        if nome not in poses:
            print("Aviso: Pose '{}' nao encontrada.".format(nome))
            continue

        if tela and passo.get("rosto_inicio"):
            tela.mostrar_rosto(passo["rosto_inicio"])

        destino = poses[nome]
        res_atual = YanAPI.get_servos_angles(list(destino.keys()))
        origem = res_atual["data"] if res_atual.get("code") == 0 else destino

        pose_meio = interpolar_pose(origem, destino, passo["fator_meio"])

        print("Executando {} (equilibrio)...".format(nome))
        YanAPI.set_servos_angles(pose_meio, runtime=passo["runtime_meio"])
        if aguardar(passo["runtime_meio"] / 1000.0, verificar_parada, verificar_queda):
            resetar_robo(tela, poses, usar_intermediaria=True)
            return False

        if tela and passo.get("rosto_final"):
            tela.mostrar_rosto(passo["rosto_final"])

        if passo.get("tts"):
            YanAPI.start_voice_tts(tts=passo["tts"], interrupt=True)

        print("Executando {} (finalizacao)...".format(nome))
        YanAPI.set_servos_angles(destino, runtime=passo["runtime_final"])
        if aguardar(passo["runtime_final"] / 1000.0, verificar_parada, verificar_queda):
            resetar_robo(tela, poses, usar_intermediaria=True)
            return False

        pausa = passo.get("pausa", 0)
        if pausa > 0 and aguardar(pausa, verificar_parada, verificar_queda):
            resetar_robo(tela, poses, usar_intermediaria=True)
            return False

    return True