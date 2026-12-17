import multiprocessing as mp
from collections import deque
from queue import Empty, Full
import config as cfg


def afficher_graphes(queue, stop_event):

    import pyqtgraph as pg
    import numpy as np
    from pyqtgraph.Qt import QtCore

    app = pg.mkQApp("Vitesses en temps reel")

    window = pg.GraphicsLayoutWidget(
        show=True,
        title="Comparaison avant / apres Kalman"
    )

    window.resize(1000, 650)

    temps = deque(maxlen=2000)

    valeurs = [
        deque(maxlen=2000)
        for _ in range(4)
    ]

    courbes = []

    titres = [
        "Vitesse Vx",
        "Vitesse Vy"
    ]

    for i, titre in enumerate(titres):

        plot = window.addPlot(
            row=i,
            col=0,
            title=titre
        )

        plot.setLabel(
            "left", "Vitesse", units="m/s"
        )

        plot.setLabel(
            "bottom", "Temps", units="s"
        )

        plot.showGrid(x=True, y=True)

        plot.addLegend()

        brute = plot.plot(
            pen=pg.mkPen("r", width=1),
            name="Sans Kalman",
            connect="finite"
        )

        filtre = plot.plot(
            pen=pg.mkPen("g", width=2),
            name="Avec Kalman",
            connect="finite"
        )

        courbes.append(
            (plot, brute, filtre)
        )

    def actualiser():

        if stop_event.is_set():
            app.quit()
            return

        nouvelles_donnees = False

        while True:

            try:

                data = queue.get_nowait()

            except Empty:

                break

            temps.append(data[0])

            for i in range(4):

                valeurs[i].append(data[i+1])

            nouvelles_donnees = True

        if not nouvelles_donnees:
            return

        t = np.array(temps)

        debut = max(
            0,
            t[-1] - cfg.GRAPH_DURATION
        )

        masque = t >= debut

        for i, (plot, brute, filtre) in enumerate(courbes):

            a = np.array(valeurs[2*i])

            b = np.array(valeurs[2*i+1])

            brute.setData(
                t[masque],
                a[masque]
            )

            filtre.setData(
                t[masque],
                b[masque]
            )

            plot.setXRange(
                debut,
                max(cfg.GRAPH_DURATION, t[-1]),
                padding=0
            )

    timer = QtCore.QTimer()

    timer.timeout.connect(actualiser)

    timer.start(
        round(1000 / cfg.GRAPH_FPS)
    )

    app.exec()


class Visualisation:

    def __init__(self):

        self.queue = mp.Queue(maxsize=500)

        self.stop_event = mp.Event()

        self.process = mp.Process(
            target=afficher_graphes,
            args=(
                self.queue,
                self.stop_event
            ),
            daemon=True
        )

        self.process.start()

    def ajouter(self, donnees):

        try:

            self.queue.put_nowait(donnees)

        except Full:

            # Ne pas bloquer l'acquisition
            pass

    def fermer(self):

        self.stop_event.set()

        self.process.join(timeout=2)

        if self.process.is_alive():

            self.process.terminate()
            self.process.join()

        self.queue.cancel_join_thread()
        self.queue.close()
