from time import ticks_us, ticks_diff   # Use to get dt value in update()
from pyb import Pin, Timer

# Preserve the existing angular scale; calculate it only once.
RAD_PER_COUNT = 2 * 3.1415 / 1440
PATCH_VERSION = "step4-small-fix-v1"


class Encoder:
    '''A quadrature encoder decoding interface encapsulated in a Python class'''

    def __init__(self, tim_chan, chA_pin, chB_pin):
        '''Initializes an Encoder object'''
    
        self.position   = 0     # Total accumulated position of the encoder
        self.prev_count = 0     # Counter value from the most recent update
        self.delta      = 0     # Change in count between last two updates
        self.dt         = 0     # Amount of time between last two updates
        self.velocity_list = []
        self.position_list = []
        self.prev_time  = ticks_us()

        self.enc_timer = Timer(tim_chan, period = 0xFFFF, prescaler = 0)
        self.channel1 = self.enc_timer.channel(1, pin=chA_pin, mode=Timer.ENC_AB)
        self.channel2 = self.enc_timer.channel(2, pin=chB_pin, mode=Timer.ENC_AB)

    def update(self):
        '''Runs one update step on the encoder's timer counter to keep
           track of the change in count and check for counter reload'''
        init_tick = ticks_us()

        # Use one snapshot so counts between two reads cannot be discarded.
        current_count = self.enc_timer.counter()
        self.delta = self.prev_count - current_count
        self.prev_count = current_count

        '''overflow & underflow'''
        if self.delta < -32768:
            self.delta += 65536
        elif self.delta > 32768:
            self.delta -= 65536

        self.position += self.delta
        #curr_tick = ticks_us()
        self.dt = ticks_diff(init_tick, self.prev_time)/1_000_000  # Convert to seconds
        self.prev_time = init_tick
    
        pass
            
    def get_position(self):
        '''Returns the most recently updated value of position as determined
           within the update() method'''
        return self.position * RAD_PER_COUNT
            
    def get_velocity(self):
        '''Returns a measure of velocity using the the most recently updated
           value of delta as determined within the update() method'''
        
        if self.dt <= 0:
            return 0.0  # No velocity interval exists immediately after zero().
        velocity = (self.delta * RAD_PER_COUNT) / self.dt #[rad/s]
        return velocity
    
    def zero(self):
        '''Sets the present encoder position to zero and causes future updates
           to measure with respect to the new zero position'''
        self.position = 0
        self.prev_count = self.enc_timer.counter()
        self.delta = 0
        self.dt = 0
        self.prev_time = ticks_us()
        pass
