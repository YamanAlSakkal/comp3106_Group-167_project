import os
import time
from agents import astar_search
from environment import DynamicGridEnvironment
import random


def draw(env: DynamicGridEnvironment, agent: tuple, path: list, step:int) -> None:
    #clear the terminal
    os.system("cls" if os.name == "nt" else"clear")

    #print the current step number
    print("Method: REPLANNING A*")
    print(f"Step:{step} |Agent: {agent} | Goal:{env.goal}")
    print("Legend:A = Agent | G = Goal | # = Wall | X = Moving Obstacle | . = Path\n")

    path_set =set(path) if path else set()
    obstacles=set(env.dynamic_obstacles)

#loops throug every cell
    for r in range(env.size):
        row = []
        for c in range(env.size):
            pos = (r, c)
            if pos ==agent:
                row.append("A")          
            elif pos== env.goal:
                row.append("G")          
            elif pos in obstacles:
                row.append("X")         
            elif pos in env.non_moving_walls:
                row.append("#")          
            elif pos in path_set:
                row.append(".")          
            else:
                row.append(" ")         
        print(" ".join(row))


#def watch_demo(size: int=12, seed:int= 2) ->None:
#For randomness 
def watch_demo(size: int = 12,seed: int= None) ->None:
    if seed is None:
        seed= random.randint(0,10000)

    # 12x12 grid 
    env = DynamicGridEnvironment(
        size=size,
        static_wall_density=0.15,
        dynamic_obstacle_density=0.08,
        obstacle_move_interval=1,
        seed=seed,
    )

    #put the agent at the start and calclate its first A* path
    agent = env.start
    obstacles = env.get_perceived_obstacles(agent)
    path, _, _ = astar_search(env, agent, env.goal, obstacles)
    step = 0

    # keep looping until the agent reachs the goal or hits 150 steps
    while agent != env.goal and step < 150:
        draw(env,agent, path,step)
        time.sleep(0.25)  

        #check if any moving obstacle stepped onto our planned path
        obstacles = env.get_perceived_obstacles(agent)
        if not path or len(path) < 2 or any(cell in obstacles for cell in path[1:]):
            #path is blocked! run A* again from where we are standing
            path, _, _=astar_search(env, agent, env.goal, obstacles)

        #pick the next square to step onto or u can stay if blocked
        next_pos=path[1] if (path and len(path) >= 2) else agent

        #move all dynamic obstacles one step and save where they used to be
        prev_obs =set(env.dynamic_obstacles)
        env.step_obstacles(agent)
        step +=1

        if env.is_collision(agent, next_pos,prev_obs):
            draw(env,next_pos,path, step)
            print("\nCRASH! Hit a moving obstacle.")
            return

        #move the agent forward and trim the step we just took off the path
        agent = next_pos
        if path and len(path) >=2 and next_pos ==path[1]:
            path = path[1:]

    #draw the final wining frame
    draw(env,agent,path,step)
    print("\nSUCCESS! Reached the goal.")


if __name__ == "__main__":
    watch_demo()
    #imma go to sleeeeeep tmr's problem lwk