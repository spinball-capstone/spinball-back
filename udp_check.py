import socket
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("0.0.0.0", 9000))
print("listening on 9000...")
while True:
    data, addr = s.recvfrom(1024)
    print(addr, data)