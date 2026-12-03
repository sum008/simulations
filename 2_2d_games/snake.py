import pygame as pg
import random
import sys

WIDTH = 600
HEIGHT = 600
CELL = 30

pg.init()
SCREEN = pg.display.set_mode((WIDTH, HEIGHT))
clock = pg.time.Clock()
font = pg.font.Font(None, 24)

def main():
    score = 0
    running=True
    pos_grid = fill_grid_pos()
    head = random.choice(pos_grid)
    snake_body = [head]

    right,left,up,down,food=True, False, False, False,False
    while running:
        if not food:
            food_pos = random.choice(pos_grid)
            food = True
        SCREEN.fill("white")
        draw_grid()
        draw_snake(snake_body)
        place_food(food=food_pos)
        if check_collision(snake_body=snake_body):
            break

        for event in pg.event.get():
            if event.type == pg.QUIT:
                running = False
            if event.type == pg.KEYDOWN:
                if not left and not right and event.key == pg.K_RIGHT:
                    right = True
                    left,up,down=False, False, False
                elif not left and not right and event.key == pg.K_LEFT:
                    left = True
                    right,up,down=False, False, False
                elif not up and not down and event.key == pg.K_UP:
                    up = True
                    left,right,down=False, False, False
                elif not up and not down and event.key == pg.K_DOWN:
                    down = True
                    left,right,up=False, False, False
                break

        move_the_snake(snake_body, right, left, up, down)

        if snake_body[-1] == food_pos:
            food = False
            score+=10
        elif len(snake_body)>1:
            snake_body.pop(0)

        score_text = font.render(f"Score: {score}", True, (255, 95, 31))
        SCREEN.blit(score_text, (10, 10))
        pg.display.flip()
        clock.tick(10)
    pg.quit()
    sys.exit()

def move_the_snake(snake_body, right, left, up, down):
    if right:
        snake_body.append((snake_body[-1][0]+CELL, snake_body[-1][1]))
    elif left:
        snake_body.append((snake_body[-1][0]-CELL, snake_body[-1][1]))
    elif up:
        snake_body.append((snake_body[-1][0], snake_body[-1][1] - CELL))
    elif down:
        snake_body.append((snake_body[-1][0], snake_body[-1][1] + CELL))

def draw_snake(snake_body):
    for i in range(len(snake_body)-1, -1, -1):
        pg.draw.rect(SCREEN, (0,0,0), pg.Rect((snake_body[i][0], snake_body[i][1]), (CELL, CELL)), CELL)

def place_food(food):
    pg.draw.rect(SCREEN, (255,165,0), pg.Rect(food, (CELL, CELL)), CELL)

def draw_grid():
    for x in range(0,WIDTH//CELL):
        for y in range(0,HEIGHT//CELL):
            rect = pg.Rect(x*CELL, y*CELL, CELL, CELL)
            pg.draw.rect(SCREEN, (0,0,0), rect, 1)

def fill_grid_pos():
    grid_arr = []
    for x in range(0,WIDTH//CELL):
        for y in range(0,HEIGHT//CELL):
            pos=(x*CELL, y*CELL)
            grid_arr.append(pos)
    return grid_arr

def check_collision(snake_body):
    head = snake_body[-1]
    if head[0] >= WIDTH or head[0]<=-CELL or head[1] >= HEIGHT or head[1]<=-CELL or head in snake_body[0:len(snake_body)-1]:
        print(snake_body)
        return True
    return False
    

if __name__ == "__main__":               
    main()