import np_image_processing
import simulation.find_path 
import simulation.edge_vis
import webcam
import socket

def formate_path(path):
    output = ''
    output += f"{int(path[0][1])} {int(path[0][0])} 0"
    for i in range(1, len(path)):
        if path[i][0] != -1:
            output += f"{int(path[i][1]) - int(path[i-1])} {int(path[i][0]) - int(path[i-1][0])} 0"
        else:
            output += f"0 0 {int(path[i][1])}$"
    return output

def main():
    input_ball_to_hit = int(input(f"Enter what kind of ball you want to hit: 0 - full, 1 - striped, 2 - black: "))
    img = webcam.main()
    #img = "photo1.jpg"
    lst_stripped_balls, lst_full_balls, white_ball, black_ball = np_image_processing.main(img)
    balls = (lst_stripped_balls, lst_full_balls, white_ball, black_ball)
    positions, chosen, path = simulation.find_path.main(balls, input_ball_to_hit)
    simulation.edge_vis.main(positions, input_ball_to_hit, chosen, path)
    #return formate_path(path[2])

if __name__ == '__main__':
    main()
    """
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.connect(('10.245.133.50', 5000))

    # message = "11.1 2.25 3 12 2 3 13 2.38 3 14 2 3 15 2 3 16 2 3 17 2 3 18 2 3 19 2.586 3 110 2 3 111 2 3 112 2 3.365 113 2 3 114 2 3 115 2 3 116 2 3 117 845.96 3 118 2 3 119 2 3 120 2.256 3$"
    # message = "1$"
    message = main()
    encMessage = message.encode('utf-8')
    # mlen = encMessage.len()

    while True:
        s.send(encMessage)
        result = s.recv(1024)

        if not result:
            print("Connection ended")
            break

        print(result.decode())
    print(message)
    """




