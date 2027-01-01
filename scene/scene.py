import pyglet
from physics import engine, body, utils
from graphics import camera
from system import system
from misc import external_force, reference, collision_visuals

class Scene:

    def __init__(self):
        # simulation
        self.engine = engine.Engine([], [])
        self.systems = [] # type: list[system.System]

        # window
        self.camera = camera.Camera(width=800, height=600)
        self._key_handler = pyglet.window.key.KeyStateHandler()
        self.camera.push_handlers(self.on_key_press)
        self.camera.push_handlers(self._key_handler)

        # miscelaneous
        self.external_force = external_force.ExternalForce(self.camera)
        self._collision_visuals = collision_visuals.CollisionVisuals(self.camera)
        self.reference = None

        # time controls
        self.play = False
        self.physics_dt = 1/120
        self.render_dt = 1/120
        self._dt_accumulator = 0

        # update function
        self.update_callback = None

    @property
    def bodies(self): return self.engine.bodies
    @bodies.setter
    def bodies(self, value): self.engine.bodies = value

    @property
    def constraints(self): return self.engine.constraints
    @constraints.setter
    def constraints(self, value): self.engine.constraints = value

    def on_key_press(self, symbol, modifiers):
        match symbol:
            case pyglet.window.key.P:
                self.play = not self.play

    def run(self, update_callback):
        self.update_callback = update_callback

        pyglet.clock.schedule_interval(self.update, self.render_dt)
        pyglet.app.run()

    def update(self, dt):
        if not self.play:
            return

        start = pyglet.clock.get_default().time()
        self._dt_accumulator += dt
        while self._dt_accumulator >= self.physics_dt:
            if pyglet.clock.get_default().time() - start > self.render_dt: # computing lags real time: drop the backlog instead of spiralling
                self._dt_accumulator = 0
                break
            self.update_callback(self.physics_dt)
            self._dt_accumulator -= self.physics_dt

    def add_body(self, body: body.Body):
        if body in self.bodies:
            return

        sprite = body.sprite_generator()
        self.camera.add_sprite(sprite)
        sprite.target = body

        self.bodies.append(body)
        self.engine.reset()

    def add_system(self, system: system.System):
        for l in system.links():
            self.add_body(l)
        self.constraints += [j for j in system.joints if not (j in self.constraints)]

        self.engine.reset()
        self.engine.collision_handler.add_collision_ignore_set(system.links())

    def apply_gravity(self, acc=utils.gravity):
        for b in self.bodies:
            if b.movable:
                b.apply_force(b.mass * acc)

    def add_reference(self):
        if self.reference != None:
            return

        self.reference = reference.Reference(self._key_handler)
        self.camera.add_sprite(self.reference.sprite_generator())

    def show_collisions(self):
        self._collision_visuals.update(self.engine.collision_handler.collisions)

    def hide_collisions(self):
        self._collision_visuals.update([])

