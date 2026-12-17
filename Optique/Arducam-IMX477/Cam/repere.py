import cv2
import config as cfg


def pixel_to_metre(x, y):

    X = (
        y / (cfg.HEIGHT-1) - 0.5
    ) * cfg.l

    Y = (
        x / (cfg.WIDTH-1) - 0.5
    ) * cfg.L

    return float(X), float(Y)


def metre_to_pixel(X, Y):

    x = (
        Y / cfg.L + 0.5
    ) * (cfg.WIDTH-1)

    y = (
        X / cfg.l + 0.5
    ) * (cfg.HEIGHT-1)

    return int(round(x)), int(round(y))


def afficher_repere(image):

    O = metre_to_pixel(0, 0)

    axe_X = metre_to_pixel(0.06, 0)

    axe_Y = metre_to_pixel(0, 0.06)

    blanc = (255, 255, 255)

    cv2.circle(image, O, 4, blanc, -1)

    cv2.arrowedLine(
        image, O, axe_X, blanc, 2
    )

    cv2.arrowedLine(
        image, O, axe_Y, blanc, 2
    )

    for texte, point in [
        ("O", O),
        ("X", axe_X),
        ("Y", axe_Y)
    ]:

        cv2.putText(
            image,
            texte,
            (point[0]+5, point[1]-5),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            blanc,
            2
        )