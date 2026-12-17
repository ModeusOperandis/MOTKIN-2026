import socket
import time

sock = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM
)

IP = "130.120.122.95"
PORT = 5005

while True:

    message = "Bonjour Observation"

    sock.sendto(
        message.encode(),
        (IP, PORT)
    )

    print("Message envoye")

    time.sleep(1)
