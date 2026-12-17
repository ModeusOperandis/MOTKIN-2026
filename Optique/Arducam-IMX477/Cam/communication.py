import socket
import json
import config as cfg


class Communication:

    def __init__(self):

        self.socket = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        self.socket.setblocking(False)

        self.adresse = (
            cfg.UDP_IP,
            cfg.UDP_PORT
        )

        self.erreurs = 0

    def envoyer(self, etat, P, detected):

        message = {
            "X": None,
            "Y": None,
            "Vx": None,
            "Vy": None,
            "detected": bool(detected)
        }

        if etat is not None:

            X, Y, Vx, Vy = etat

            message.update({
                "X": float(X),
                "Y": float(Y),
                "Vx": float(Vx),
                "Vy": float(Vy)
            })

        data = json.dumps(
            message,
            allow_nan=False
        ).encode("utf-8")

        try:

            self.socket.sendto(
                data,
                self.adresse
            )

        except OSError:

            self.erreurs += 1

    def fermer(self):

        self.socket.close()

        print("Erreurs UDP :", self.erreurs)