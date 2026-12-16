"""Interface visuelle 2D; le calcul physique est effectué par MuJoCo."""
import argparse
import importlib.util
import math
from pathlib import Path
import time
import tkinter as tk
from tkinter import ttk, messagebox
from config import TOTAL_LENGTH, TOTAL_WIDTH, FIELD_LENGTH, FIELD_WIDTH, BALL_RADIUS, PADDLE_RADIUS, DT
from simulator import Simulation


class App:
    def __init__(self, root, controller=None):
        self.root = root
        root.title("MOTKIN-BENCH | Simulation MuJoCo")
        root.geometry("1140x580")
        root.minsize(800, 450)
        self.sim = Simulation()
        self.controller = controller
        self.paused = False
        self.transparent = True
        self.selected = None
        self.kick_direction = -1
        self.scale = 1
        self.cx = self.cy = 0
        self.last = time.perf_counter()
        self.accum = 0.0
        toolbar = ttk.Frame(root, padding=10)
        toolbar.pack(fill="x")
        ttk.Label(toolbar, text="MOTKIN-BENCH", font=("Segoe UI", 15, "bold")).pack(side="left")
        ttk.Button(toolbar, text="Réinitialiser (R)", command=self.reset).pack(side="right", padx=3)
        self.pause_button = ttk.Button(toolbar, text="Pause (P)", command=self.toggle_pause)
        self.pause_button.pack(side="right", padx=3)
        ttk.Button(toolbar, text="Lancer la bille (Espace)", command=self.kick).pack(side="right", padx=3)
        ttk.Button(toolbar, text="Opacité des bras (T)", command=self.toggle_transparency).pack(side="right", padx=3)
        self.canvas = tk.Canvas(root, bg="#17262d", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True, padx=10)
        self.status = ttk.Label(root, padding=10, justify="left", font=("Consolas", 10))
        self.status.pack(fill="x")
        ttk.Label(root, text="Mode code : le contrôleur Python impose les consignes." if self.controller else "Mode libre : cliquer dans la zone d'un robot et glisser pour commander son palet. La chaîne reste fermée et ses mouvements sont limités.", padding=(10,0,10,10)).pack(fill="x")
        self.canvas.bind("<Button-1>", self.click)
        self.canvas.bind("<B1-Motion>", self.drag)
        self.canvas.bind("<ButtonRelease-1>", self.release)
        root.bind("r", lambda e: self.reset())
        root.bind("p", lambda e: self.toggle_pause())
        root.bind("t", lambda e: self.toggle_transparency())
        root.bind("<space>", lambda e: self.kick())
        root.after(10, self.tick)

    def world(self, event):
        return (event.x-self.cx)/self.scale, (self.cy-event.y)/self.scale

    def pixel(self, xy):
        return (self.cx+xy[0]*self.scale, self.cy-xy[1]*self.scale)

    def click(self, e):
        if self.controller is not None:
            return
        x, y = self.world(e)
        if abs(x) > TOTAL_LENGTH/2 or abs(y) > TOTAL_WIDTH/2:
            return
        self.selected = "left" if x < 0 else "right"
        self.sim.set_target(self.selected, x, y)

    def drag(self, e):
        if self.selected is not None:
            self.sim.set_target(self.selected, *self.world(e))

    def release(self, e):
        self.selected = None

    def reset(self):
        self.sim.reset()
        self.accum = 0
        self.kick_direction = -1

    def toggle_pause(self):
        self.paused = not self.paused
        self.pause_button.configure(text="Reprendre (P)" if self.paused else "Pause (P)")
        self.accum = 0

    def toggle_transparency(self):
        self.transparent = not self.transparent

    def kick(self):
        self.sim.launch_ball(self.kick_direction*0.50, 0.025)
        self.kick_direction *= -1

    def rect(self, x1, y1, x2, y2, **kwargs):
        a,b = self.pixel((x1,y1)),self.pixel((x2,y2))
        return self.canvas.create_rectangle(*a,*b,**kwargs)

    def disk(self, point, radius, **kwargs):
        x,y = self.pixel(point)
        r = radius*self.scale
        return self.canvas.create_oval(x-r,y-r,x+r,y+r,**kwargs)

    def line(self, a, b, **kwargs):
        return self.canvas.create_line(*self.pixel(a),*self.pixel(b),**kwargs)

    def draw(self):
        c = self.canvas
        c.delete("all")
        w,h = max(1,c.winfo_width()),max(1,c.winfo_height())
        self.scale = min((w-52)/TOTAL_LENGTH, (h-80)/TOTAL_WIDTH)
        self.scale = max(1,self.scale)
        self.cx,self.cy = w/2,h/2
        hx,hy = FIELD_LENGTH/2,FIELD_WIDTH/2
        self.rect(-TOTAL_LENGTH/2,-TOTAL_WIDTH/2,TOTAL_LENGTH/2,TOTAL_WIDTH/2,fill="#526776",outline="#9aafb9",width=2)
        self.rect(-hx,-hy,hx,hy,fill="#28444c",outline="#d6e0e2",width=3)
        self.line((0,-hy),(0,hy),fill="#8dabb0",dash=(4,6),width=1)
        self.disk((0,0),0.025,outline="#64848b",width=1)
        for side,robot in self.sim.robots.items():
            motors,elbows,tip = robot.links()
            solid = "#69b5ff" if side=="left" else "#ff9d47"
            arm = ("#547c9c" if side=="left" else "#9a795d") if self.transparent else solid
            for motor,elbow in zip(motors,elbows):
                self.line(motor,elbow,fill=arm,width=max(3,round(0.010*self.scale)),capstyle="round")
                self.line(elbow,tip,fill=arm,width=max(3,round(0.010*self.scale)),capstyle="round")
                self.disk(motor,0.015,fill="#647580",outline="#a8bdc7",width=2)
                self.disk(motor,0.006,fill="#263640",outline="#adc3ca")
                self.disk(elbow,0.007,fill=arm,outline="#b2c1c6",width=1)
            self.disk(tip,PADDLE_RADIUS,fill=solid,outline="white",width=1)
        state=self.sim.state()
        self.disk(state["ball"]["position_m"],BALL_RADIUS,fill="#fff8d5",outline="#e7c56d",width=1)
        for x,label in ((-0.25,"ROBOT 1"),(0.25,"ROBOT 2")):
            c.create_text(*self.pixel((x,-0.10)),text=label,fill="#cedbe0",font=("Segoe UI",10,"bold"))
        c.create_text(w/2,18,text="Terrain 384 × 164 mm  |  Maquette 640 × 180 mm",fill="#cedbe0",font=("Segoe UI",10))
        ball=state["ball"]
        lines=[f'Bille      x={ball["position_m"][0]*1000:7.1f} mm  y={ball["position_m"][1]*1000:7.1f} mm  vx={ball["velocity_m_s"][0]:6.3f} m/s  vy={ball["velocity_m_s"][1]:6.3f} m/s']
        for side,label in (("left","Robot 1"),("right","Robot 2")):
            r=state["robots"][side]
            q1,q2=(math.degrees(q) for q in r["motor_angles_rad"])
            lines.append(f'{label}    x={r["position_m"][0]*1000:7.1f} mm  y={r["position_m"][1]*1000:7.1f} mm  q1={q1:6.1f}°  q2={q2:6.1f}°')
        mode = "PAUSE" if self.paused else ("MODE CODE" if self.controller else "MODE LIBRE")
        lines.append(f'Temps simulation : {state["time_s"]:7.2f} s   |   {mode}')
        self.status.configure(text="\n".join(lines))

    def tick(self):
        now=time.perf_counter()
        elapsed=min(now-self.last,0.050)
        self.last=now
        if not self.paused:
            self.accum+=elapsed
            steps=int(self.accum/DT)
            if steps:
                if self.controller is not None:
                    try:
                        self.controller(self.sim, self.sim.state())
                    except Exception as e:
                        self.paused = True
                        self.pause_button.configure(text="Reprendre (P)")
                        self.accum = 0
                        messagebox.showerror("Erreur contrôleur", str(e))
                        self.draw()
                        self.root.after(16,self.tick)
                        return
                self.sim.step(steps)
                self.accum-=steps*DT
        self.draw()
        self.root.after(16,self.tick)


def load_controller(path):
    if path is None:
        return None
    spec = importlib.util.spec_from_file_location("motkin_user_controller", path)
    if spec is None or spec.loader is None:
        raise ValueError("Impossible de charger le fichier contrôleur.")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if not callable(getattr(module, "update", None)):
        raise ValueError("Le contrôleur doit définir update(sim, state).")
    return module.update


def main():
    parser = argparse.ArgumentParser(description="Simulateur MOTKIN, vue de dessus")
    parser.add_argument("--controller", type=Path, help="Fichier Python local avec update(sim, state)")
    args = parser.parse_args()
    root=tk.Tk()
    try:
        App(root, load_controller(args.controller))
    except ModuleNotFoundError as e:
        messagebox.showerror("Dépendance manquante", f"{e}\nInstallez les dépendances : python -m pip install -r requirements.txt")
        root.destroy()
        return
    root.mainloop()


if __name__=="__main__":
    main()
