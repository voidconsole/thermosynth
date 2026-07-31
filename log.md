i started this because i wanted a proper hotplate for soldering and general temperature controlled work, like holding sugar at 186C before it decomposes into fructose. i was tired of caramelizing the sugar stopping me from making an effective mixture with potassium nitrate. i looked at those 65w smd hotplates with built in displays and realized that for almost the same money i could buy a 1000w kitchen hotplate, an esp8266, a thermocouple, a max6675, an ssr and just build the controller myself. way more interesting than buying.

i spent a while figuring out thermocouples and max6675 modules. looked at different probes, prices, whether the thick screw-type probe would work, whether i should buy the module separately, and eventually got one working. seeing a real temperature come from something i wired together was satisfying.

once i had the temperature i didn't want to stare at serial monitor. i immediately wanted a web interface. first it was just displaying the temperature. then i wanted it to update in real time. then manual heater controls. then i started thinking about the interface itself instead of just functionality. i wanted it to feel modern, clean, almost like software instead of an arduino project. eventually i ended up planning a dashboard with graphs, setpoints, pid values and telemetry. so yeah ended up making it.
i locked the ESP's IP address to 10.3.14.86, where 10.3.14 is my local ip and 86 is the device (taken from the boltzmann constant when expressed in eV) via DCHP reservation from my router. Unsurprisingly i set the port to 273. Gemini did a good job at writing the tedious css inferring my designs.
<img width="1064" height="913" alt="image" src="https://github.com/user-attachments/assets/9af7cd78-c2b7-448a-9da2-17fa2c08ae1b" />
<img width="585" height="218" alt="image" src="https://github.com/user-attachments/assets/0104ef24-c1ac-40d5-b5a2-2f860e53a017" />


i also started thinking about architecture. should the esp host everything? should i run another server? eventually i realized the esp doesn't actually have to do much. it just has to expose data. the browser can do almost all the heavy lifting. the esp becomes a little api.

then i thought about the control theory, and while a bang-bang controller should be enough.... i wanted pid. it was something i wanted to write from a long while, and perhaps will give me a warm-up for my active stabilization in voidconsole/accelrus. 
i knew what the terms meant and how they behaved, but i wanted to actually implement it in a real world project.

what proportional meant, well, it's literally in the name. more error means more power. double the error, double the correction.

then derivative. i thought about what i actually cared about. if the error is decreasing, that's good. if it's constant, something is wrong because i'm not getting closer. if it's increasing, that's much worse. derivative is really just measuring whether i'm winning or losing.

integral confused me for the longest time.

everyone explains it as accumulated error, but i couldn't understand why i should accumulate error from the very beginning. if i'm heating from room temperature to 220c, obviously there's going to be huge error for several minutes. the heater is already doing everything it can. why should that history matter later? i started thinking maybe a moving window makes more sense. or maybe a leaky bucket. or maybe i shouldn't measure accumulation at all, but whether the temperature has stagnated. maybe the second derivative. maybe measure how constant the error has been instead. i kept trying to replace integral with something that sounded more physically meaningful.

eventually i understood that integral isn't trying to remember history for the sake of history. it's correcting a persistent bias. if proportional gets me close but never quite reaches the target because heat loss balances heater power, then integral slowly pushes harder until that remaining error disappears. its for when the proportional terms just matches the heat loss and reaches an equilibrium below the target.

then i started thinking about actuator limits.

pid can ask for literally anything from negative infinity to positive infinity. but my heater only has one hundred percent power. at first that felt stupid because i thought that meant almost every pid output would just get clamped to either zero or one hundred most of the time.

then i realized the controller and the heater aren't the same thing.

the controller requests power.

the heater delivers whatever it physically can.

those are two different systems. also, thats what fine tuning the pid does, besides making it accurately reach target fast, is it makes most outputs unsaturated near the target.

and for a heater, being at one hundred percent for most of the warm-up isn't actually bad. that's literally the fastest possible way to heat it. there's no point carefully calculating sixty-three percent power when you're two hundred degrees away from the target.

that led me to another realization. why even use pid when i'm far away?

if the error is huge, just use one hundred percent.

if i've overshot badly, just use zero.

only enable pid near the target where precision actually matters. so i set the PID to be enabled only near $\pm 40$ from the target, and rest of the time, its either on or off. 

then i got to the ssr. \[mechanical relays arent a good choice cause they'll wear out very rapidly from control action every 2 seconds\]

i first imagined pwm, but then realized that's not really what's happening. the heater has huge thermal inertia. the ssr doesn't need high-frequency pwm. instead i can choose a window, like two seconds, and if pid says thirty percent power then the heater stays on for six hundred milliseconds and off for the remaining one point four seconds. pwm over seconds instead of microseconds. 


then i wrote controller.

i didn't want a pid library because i wanted to understand every variable myself. otherwise i mean what is the point of this project.

so i wrote proportional.

then integral.

then derivative.
<img width="698" height="599" alt="image" src="https://github.com/user-attachments/assets/9c2b5c87-ad0d-4b16-bc2c-cc7d1d1a4e9f" />

then started fixing the details.

fixed timestep.

consistent units.

sampling every five hundred milliseconds.

computed derivative properly.

integral accumulation.

output limiting.

sliding ssr window.

safety cutoff.
<img width="688" height="904" alt="image" src="https://github.com/user-attachments/assets/2d9e8902-2439-409f-b7a2-0ecaf00e263c" />



at some point i realized i started asking "should integral even exist here?", "why does the controller request impossible values?", "should pid even be running when i'm far from the target?", "is the actuator a separate system?". those felt like much better questions, because they give answers that produce dramatically more insights.

by the end i (hope) built the foundation of a laboratory temperature controller. i have a thermocouple reading live temperatures over wifi in a clean dashboard, my own pid controller, a time-proportional ssr output, safety cutoffs, and i actually understand why each part exists instead of just copying code from somewhere. 
the next step is tuning it against a real hotplate and making it behave well.

and i have another insane idea, instead of just setting the temperature to a constant, i let the user input functions of temperature (elementary functions + trig & exponential for now), so the machine will try to match the function's output temperature at each input of time. 
\[and HENCE the name thermosynth\]





---
I was testing the PID with an LED, and it certainly seemed to work; the integral continuously rising for there is no heater to increase the temperature, and the proportional term being constant. Both change, when I hold the thermocouple in my hand, akin to a small heater. 

---
Also the graph somewhat resembled logarithmic growth, hinting at Newton's heating laws. 
<img width="1112" height="388" alt="image" src="https://github.com/user-attachments/assets/717e5158-02bd-4d5a-9270-eb94423099a6" />
