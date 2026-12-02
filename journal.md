## [#174 — dynamic proportional gain and thermal synthesizer function](https://github.com/voidconsole/dimensionless/issues/174)

so i thought of making the p gain dynamic because in #162 i found that it seemed too high at lower values and too low for the higher values. a linear function ought to do it.
for starters i picked initial value of kp = 1 for t = 100 and kp = 3 for t= 400, and by linear interpolation as kp = 1+  2(t-100)/(400-100) =1 + (t-100)/150  so kp=  (50 + t)/150.
i'll have to fine tine the numbers once i get back home to thermosynth, but this ought to do it.

also i decided to finally pursue my idea of a user defined function of time which returns the temperature and the page takes that as the setpoint, which i talked about at the end of #105. i had initially decided to have a large time step, like about 5-10 minutes depending on what i see from my tests, but then i decided i'll let it be user adefined on the website, along with the start time and end time, because why not. i thought of setting the time units in minutes to have a reasonable stepsize, and limited it on the bottom end so it does not push the api calls and hurt performance. api calls because i decided to run it on the web itself using js setintervals to avoid overhead on the controller. the downside was that if the website goes offline the setpoint stops updating. i thought that was a reasonable tradeoff. i allowed for + - * ^ / along with sin, cos ln and exp() as allowed functions, and implicit multiplication. parser was straightforward for i just used regex to replace and clean with corresponding js functions unlike in tars math handler where regex is too expensive and types like lattices and quaternions. the regex cleaned to make a js function, and a few helper functions to timekeep and input current time into it and compute values. [ honestly, this would have been so much more elegant had i used tars to write this. perhaps i'll rewrite it in tars just for the sake of it once i made stable version :P or as another excuse its a good way to stress test tars on hardware with nonlinear dynamics. ]
i also limited the function to be defined only if they are within the allowed range of 40,400 C and if beyond that then it saturates. 
and a little nice touch to display setpoints in the graph as well, subtly to not draw too much attention. 

and with that i can now finally call it thermosynth because it works as a thermal synthesizer, for you can now play temperature XD.

---
_Tue, Dec 1, 07:39 PM_



## [#162 — thermosynth non-linear pid tuning](https://github.com/voidconsole/dimensionless/issues/162)

 October 26, 2026  
**Comments:** 2

so i finally got the time to tune the pid for thermosynth.  
so for the first run, kp 2.3 and ki,kd,h =0. i thought of keeping h=0 until i tune ki and kd. i'll make it higher once i find find out a linear pid cant pull it off. so i had set point 120,, and it overshot to 160, but then settled to 113 and oscliated slowly from 113 to 118 and cycled. there.

for the next run, i sought h=0, i= 0.02, d =20, with p = 1.5, to try reduce overshoot.  
and it setpoint 50, it shot till 177. then the d term kept it at 152, but after a while it dropped to 147, i think the integral built up. and yeah it was cycling in that range over a period of a minute or two.

i changed p to 1 and d to 35.  
i also changed the control from 40 to 60, because i think it need control a lot more. at the lower bound. for the higher bound i realized it needed lot less so i made it 20.  
i think d is a little too much for this, because i saw in the last run it was pushing hard before this. okay so after seeing the results yes the d was bad because although it shot only till 138 for setpoint 120, it hovered at 135 cycling there.

at this point ill reduce d to like 10 and try increasing the i a bit and the h term. ill try an agressive h, 2.14 so a scale of 3.14 as apower skew, and if things go too bad then ill reduce it.

(on a side note, i again saw the agressive heatup. so i cooled it superfast by pouring water on it, so its kept droppping until all water bboiled away, from 135 to 90, but as the water boiled away, it again rapidly came back up to 125 and even 130 cause of the heat rushing in from the sides and it always amuses me how so much temperature can rise with everything powered off.)

so the h value did not affecty is as much asi thought it would, it overshot by 20 though kp was 1.5. ill try reducing it much and also increasing ki. it dropped to 127 which i think is cause of the h term. ill try decreasing it.

ahh i just notices its the massive ki term. so i reduced it by half but hten i realized this was because it winds when i pause it. so i added a reset function when the master power was off.

and for the initial run kd 10, ki 0.01, kp 0.5 and h= 1.4 did seems to do a better job, setpoint 120 and reached a peak of 127.5 at 177 seconds. and soon it dropped lower and lower to 116 and then climbed to 123 and then back down to 114 to 119 and climbing. to 123.. it is dampening but extremeley slowinly. well it did settle to +- 2C after 30 mins  
id say kp is too low, and the integral is causing some ringing i think. i had overlooked that the derivative noise is going to affect this a lot, because for a noise of +-0.5K, the d term would spike a lot, as i saw. i also looked up some sources and found filtred derivative, for smoothening the noise with a coeffcient.

```cpp
float Kp = 1;
float Ki = 0.005;
float Kd = 20;
const float dt = 0.5;  // PID timestep in seconds
float integral = 0;
float lastError = 0;
float derivative = 0;
const float dA = 0.15f;  // coeff for ~3 s smoothing at 0.5 s steps; avoid sensor noise for derivative
const float h = 1.14;        //2.14 for max scale pid output after normalization 100*(ouput/100)^c where max value of c is h + 1 = 3.14

// for progressbar
float p = 0;
float i = 0;
float d = 0;

float computePID(float error) {
  integral += error * dt;
  integral = constrain(integral, -100, 100.0 / Ki);  // windup; allowed negative 
  derivative += dA * ((error - lastError) / dt - derivative);
  float P = error * Kp;
  float I = integral * Ki;
  float D = derivative * Kd;
  lastError = error;
```

okayyy soo this run seemed much better, started from 87 but clearly derivative took the lead, and it did not blow right past up, it slowed down a lot lto as it approached setpoint 120 and slowly climbed up to 120, and maintained it within 0.5K, but i think it being lower for a lot of time th integral pushed it forward towards 124, which it corrected back because of the negative windup i just added, and again cam back to about 120.

now ill try to have an integral window of +- 5K from setpoint that it'll integrate only in that range.

```cpp
if (fabsf(error) <= 5.0f) {
    integral += error * dt;
    integral = constrain(integral, -60.0 / Ki, 60.0 / Ki);
}
```

i also changed the max integral windup range to 60 instead of 100.  
im thinking to add a base ramp to the pid output, to have it minimum at 5% output. but i think that would bias wayy too much.

on a future note, i think i should consider changing h value with temprature, as at higher temperatures at 400 the radiation will cause temp to drop more agressively. so i think 1.7 aat 60 to 0.3 or 0.4 at 400 C would make sense. have to check though.

```cpp
if (fabsf(error) <= 20.0f) {
    integral += error * dt;
    integral = constrain(integral, -40.0 / Ki, 40.0 / Ki);
}
```

mmm this is sorta performing worse, its oscillating from 125 to 111 slowly.  
ill have to look this up tomorrow and call it a day, its about 4:30 am and ill probably have better ideas in my sleep

---

_Mon, Oct 26, 04:41 AM_

**Comments**

- **October 26, 2026:** “i just realized the temperature varying h constant i already took care of in #148 and #151, so what was left was fine tuning this”
- **December 1, 2026:** “I'm also considering making p temperature varying, for it seems too high for a lower value and too less for a higher temperature”

## [#151 — handling non linearity of thermal system and skewing PID output](https://github.com/voidconsole/dimensionless/issues/151)

 September 10, 2026  

in thermosynth to tune the pid i started with P and a value of 2.2 seems good, for when it activates, initially output is 100 so a P value of 2 makes up without much jump., i also had constrain integral from windup.

before i could set the gains for I or D, i remembered that my thermal system is non linear

so i ran a full run and off with accuracy in data from 40-380 before untuned pid kicked in as in #148

to account for this, i thought to skew the output as `output = 100* ((output/100)**scalingCurve)` // low output is punished much more than high output for k>1  
where scaling curve = c and is a real value >1.

i thought of arbitrarily keeping the value about 2-3 and experimentally changing it, but it felt wrong to choose an arbitary value so i decided to analyse the rate of gain and loss.

i used to data to find the loss and rise functions  
for rise which is sorta quasi-linear if fit:  
$$T_{\text{h}}(t) = 1.3530 \cdot t - 18.83$$ so rate would be 1.3530K/s  
or for a quadratic fitting (for the measurement of 40C to 380C):  
$$T_{\text{h}}(t) = $$-0.001043 \cdot t^2 + 1.5954 \cdot t + 40$$  
thus rate $$\frac{dT_{\text{h}}}{dt}(t) = 1.5954 - 0.002087 \cdot t$$

for cooling was much simpler:  
$$T_{\text{c}}(t) = 43.51 + 336.49 \cdot e^{-0.001749 \cdot t}$$  
and thus rate $$\frac{dT_{\text{c}}}{dt}(t) = -0.5885 \cdot e^{-0.001749 \cdot t}$$

for t >=0  
changing these to express in T, for 40<T<380  
$$\frac{dT_{\text{h}}}{dt}(T) = \sqrt{2.7122 - 0.004172 \cdot T} \quad \left[\text{^∘ C/s}\right]$$  
and  
$$\frac{dT_{\text{c}}}{dt}(T) = 0.0761 - 0.001749 \cdot T \quad \left[\text{^∘ C/s}\right]$$

[while i know i can model the system like CdT​/dt=P​−K​(T−T_a​)−R​(T_K^4​−T_a,K^4​)​ and set P =V/R^2 by measuring resistance when on and P=0 when off to get the more physically meaningful equation, its extra steps for finding K (for convection) and R (for radiation) and needs temperature in kelvin and its unnessary for my current usecase,and might end up not accurately modelling it, so i went with the raw data fitting.]

initially i made a quick visualizer to see how the slope changes at different temperatures for cooling and heating

and now that i had the loss and gain functions, (gain>0 and loss <0) i thought of setting k as a simple proportion of ratios, c= -h * gain(T)/loss(T) for some h >= 1 so that when loss is much smaller than gain, the c is raised and the punishment for low ouput is made higher, and when they are equal or similar the value is close to h. since i want c = 1 when gain=-loss, h should be 1. however i soon realized this would skew the data by a lot when loss is very low as compared to gain, as it often is, and c would blow up as loss gets closer to 0.

then i had an insight that if we instead consider c = 1 + (gain + loss) /(gain + |loss|) this would always be >1 and always less than 2 , so i multiplied it by h>0 so `c = 1 + h(gain + loss) /(gain + |loss|)` and now its clamped to [1, 1+h] which allows me to control h. this maximum occurs when loss = 0, thereby solving the older problem when loss becomes low.  
the minimum occurs when gain = -loss where then c would be 1 and thus output would be unaffected which seems about right.

so the function would be  
$$c(T) = 1 + h \cdot \frac{\sqrt{2.7122 - 0.004172 \cdot T} - 0.001749 \cdot T + 0.0761}{\sqrt{2.7122 - 0.004172 \cdot T} + 0.001749 \cdot T - 0.0761}$$

now to decide h, i tried out a few curves to see which would be right for the maximum punishment when loss is very low.  
a value between 3 and 4 seems about right, when 80% output corresponds to 50% and nicely a value of 3.14 matches this, and ofcourse i picked it. this corresponds to when h = 2.14.  
and i think thats about right, though im skeptical the skew might be too mild so later i might change h to 3.14.

and now i can finally tune ki and kd.

---

_Thu, Sep 10, 06:09 PM_

## [#148 — thermal analysis of the thermosynth](https://github.com/voidconsole/dimensionless/issues/148)

 September 8, 2026  

tuning the pid i thought of understanding the thermal m(Xiel of the heater and here are a few experiments

the heating which looks linear for most part but the rate decreases as it hotter for the radiation loss becomes quite large. (attached csv datasets, as i later added the feature of downloading an svg asset)

and as for the cooling, it follows a long exponential.

with more analytic tools, and the feature of exporting data.  
i could find that

| | Heating Phase | Cooling Phase |
|---|---|---|
| Time Interval | 0s to 389s (00:00 – 06:29) | 389s to 3,120s (06:29 – 52:00) |
| Duration | ~6.5 minutes (389 seconds) | ~45.5 minutes (2,731 seconds) |
| Temperature Range | 28.5 °C to 428.1 °C | 428.1 °C down to 41.8 °C |
| Peak / Extreme | Maximum temp reached: ~428 °C – 432.5 °C | Asymptotic tail approaching ~38 °C |
| Profile Shape | Sigmoidal (S-curve / Logistic rise) | Exponential Decay ($T(t) \propto e^{-kt}$) |

1. Part 1: Heating Phase (0s – 389s)

Rapid Thermal Rise: Temperature rises sharply by over $400\text{ }^\circ\text{C}$ in under 6.5 minutes, representing an overall average heating rate of $62.3\text{ }^\circ\text{C/min}$ ($1.04\text{ }^\circ\text{C/s}$).

Max Heating Rate: The steepest acceleration occurs between 100s and 250s, reaching a peak rate of $115.5\text{ }^\circ\text{C/min}$ ($1.93\text{ }^\circ\text{C/s}$).

Behavior Profile: Follows a standard sigmoidal heating curve:

- Initial Induction (0s – 50s): Slight initial lag near room temperature ($28.5\text{ }^\circ\text{C}$).
- Linear Heating (50s – 300s): High-power rapid temperature rise.
- Thermal Inflexion (300s – 389s): Deceleration near the crest before peaking at $428.1\text{ }^\circ\text{C}$.

2. Part 2: Cooling Phase (389s – 3,120s)

Newtonian Cooling Behavior: Following peak temperature, heat input stops and the system cools down smoothly following Newton's Law of Cooling (exponential decay).

Cooling Rate & Half-Life:

- The temperature decay constant is approximately $k \approx 0.00157\text{ s}^{-1}$.
- The thermal half-life of the cooling system is ~7.37 minutes (442 seconds), meaning the excess thermal energy drops by $50\%$ roughly every 7.4 minutes.

Asymptotic Level: The cooling curve levels off near the end of the 52-minute run, asymptotically approaching an ambient/baseline equilibrium temperature of ~38.2 °C.

this data has some untuned pid after 400C, which caused fluctuations there.

and an analysis of the steady state at room temperature shows

The uploaded file thermosynth_2026-09-07T17-07-35-155Z.csv contains 466 temperature log records over a total duration of 523 seconds (~8 minutes and 43 seconds).

Key Summary Statistics

- Duration: 0s to 523s (0:00 to 8:43)
- Sample Count: 466 entries
- Mean Temperature: 30.31°C
- Median Temperature: 30.30°C
- Temperature Range: 29.50°C to 30.80°C
- Standard Deviation: 0.23°C

Temperature Trajectory

The dataset reflects a highly steady ambient or thermal equilibrium state centered around 30.3°C, with minor sensor fluctuations bounded within a ~1.3°C window.

which i think is accurate enough for my uses.

this large asymmetry in the heater in heating vs cooling makes me think if i should scale the time proportioned pid output to ouput*= (output/100)^n for a suitable n value, such that the lowers output values affect power much less aggressively than a larger pid, than a linear scale.

i am yet to tune the pid, but before that, one unusual insight caught my eye

## A hot plate and a piece of ice

[a hot plate left to cool, turned off, then placed a small piece of ice on top of the cast iron bed, at the center, indirectly above the thermocouple. it causes a sudden dip as expected (a little slow cause high thermal mass) but then, as the ice melts and becomes water, it slowly rises in temperature and then comes down slower?? then as the water evaporates it spiked a bit suddenly?? how can it gain heat with everything off, violating energy conservation?]

i honestly thought this was evidence that my thermocouple is malfunctioning.  
after exploring this more, this could be explained by two phenomena, the first one when ice melts, it effective takes up heat as latent of fusion and thus causes a massive heat drop, but as all ice is gone and only water is left it no longer aborbs heat as well as ice, so heat from the sides of the place flow from the side to the center, this effect is mild, because water is also very good absorber and takes a lot of heat to vaporize. the spike is when there is no water left, nothing to suck up heat from the middle, all the heat from the sides rushes back to the middle of the bed where the sensor is, causing a temperature increase at the center. the key idea was to think of the temperature field and not assume the sensor resembles the whole bed.

- [thermosynth_2026-09-08T04-48-26-097Z.csv](https://cdn.jsdelivr.net/gh/voidconsole/assets/2026/09/08/148-1788856454985-9euryy.csv)
- [thermosynth_2026-09-08T05-34-29-035Z.csv](https://cdn.jsdelivr.net/gh/voidconsole/assets/2026/09/08/148-1788856456406-juk56z.png)
- [thermosynth_2026-09-07T17-07-35-155Z.csv](https://cdn.jsdelivr.net/gh/voidconsole/assets/2026/09/08/148-1788856459642-kaacwj.csv)

---

_Tue, Sep 8, 02:04 PM_

## [#147 — made the casing of thermosynth](https://github.com/voidconsole/dimensionless/issues/147)

 September 8, 2026  

for thermosynth in #105

constructed the outer casing and support for the hotplate, coated the bare carboard edges with molten plastic, added control emergency switch and added thermal insulation for inner components, and placed esp32 in a way to minimize wifi interference from the hotplate, hosted the site, made a qr code and pasted it to the side.

now its a rigid machine with proper ventilation and works as a standalone machine.

![image.png](https://cdn.jsdelivr.net/gh/voidconsole/assets/2026/09/08/147-1788851182513-moaz7a.png)  
![image.png](https://cdn.jsdelivr.net/gh/voidconsole/assets/2026/09/08/147-1788851179387-kq9vdb.png)  
![image.png](https://cdn.jsdelivr.net/gh/voidconsole/assets/2026/09/08/147-1788851169863-qkbff5.png)  
![image.png](https://cdn.jsdelivr.net/gh/voidconsole/assets/2026/09/08/147-1788851176246-zwoo40.png)  
![image.png](https://cdn.jsdelivr.net/gh/voidconsole/assets/2026/09/08/147-1788851172319-irkmom.png)  
![image.png](https://cdn.jsdelivr.net/gh/voidconsole/assets/2026/09/08/147-1788851160407-huf4cf.png)  
![image.png](https://cdn.jsdelivr.net/gh/voidconsole/assets/2026/09/08/147-1788851163303-qnf4pp.png)  
![image.png](https://cdn.jsdelivr.net/gh/voidconsole/assets/2026/09/08/147-1788851166397-z0iwp3.png)

---

_Tue, Sep 8, 12:35 PM_

## [#139 — accidentally looked into triacs](https://github.com/voidconsole/dimensionless/issues/139)

 August 25, 2026  

i had cut the power cord of the heater in #thermosynth to extend it, and there was a mistake in soldering, and the machine didnt turn on when i powered it on in its webpage.  
the ssr 40da fotex which has an led did light up upon esp commands. this was cause the soldering had a open loop. i wasnt aware and thought the ssr might be damaged cause of the spark that happened initially, though it seemed pretty robust. so i realized the flaw was in the solder via the multimeter, but i wanted to see the change in resistance of the relay as the control loop was closed. strangely enough, it when went from 50Mohms to 0.5k Ohms and not a few milli ohms as i had expected, to form a closed circuit. which is when i looked it up and realized they only close when they have an trigger voltage AC across it, and the multimeter's dc does not trigger it. it works by detecting an ac and then triggering the triac to be on, which then closes the circuit.

---

_Tue, Aug 25, 06:33 PM_

## [#107 — Resemblance of logarithmic growth in measured temperature](https://github.com/voidconsole/dimensionless/issues/107)

 July 31, 2026  
**Comments:** 1

I was testing my thermocouple for thermosynth and it was reassuring to see a logarithmic-ish growth of temperature with sensor noise, when on human skin contact, which matchs with Newton's laws of heating.

<img width="1112" height="388" alt="Image" src="https://github.com/user-attachments/assets/da11e969-5b7f-4dca-9232-bab85b0923e9" />

I'll verify this properly once I have it set up and fixed to a hotplate, and perhaps extract the datapoints to see how much it deviates.

**Comment — September 8, 2026:** “this represents the one graph when the sensor held at a particular temperature at an instant and kept there, unlike in the case of the hotplate where its continuously heated as in #148”

## [#105 — Turned a naive hotplate into a wifi-controlled PID temperature bed](https://github.com/voidconsole/dimensionless/issues/105)

 July 31, 2026  
**Comments:** 1

> [!NOTE]  
> [thermosynth](https://github.com/voidconsole/thermosynth)

i started this because i wanted a proper hotplate for soldering and general temperature controlled work, like holding sugar at 186C before it decomposes into fructose. i was tired of caramelizing the sugar stopping me from making an effective mixture with potassium nitrate. i looked at those 65w smd hotplates with built in displays and realized that for almost the same money i could buy a 1000w kitchen hotplate, an esp8266, a thermocouple, a max6675, an ssr and just build the controller myself. way more interesting than buying.

i spent a while figuring out thermocouples and max6675 modules. looked at different probes, prices, whether the thick screw-type probe would work, whether i should buy the module separately, and eventually got one working. seeing a real temperature come from something i wired together was satisfying.

once i had the temperature i didn't want to stare at serial monitor. i immediately wanted a web interface. first it was just displaying the temperature. then i wanted it to update in real time. then manual heater controls. then i started thinking about the interface itself instead of just functionality. i wanted it to feel modern, clean, almost like software instead of an arduino project. eventually i ended up planning a dashboard with graphs, setpoints, pid values and telemetry. so yeah ended up making it.  
i locked the ESP's IP address to 10.3.14.86, where 10.3.14 is my local ip and 86 is the device (taken from the boltzmann constant when expressed in eV) via DCHP reservation from my router. Unsurprisingly i set the port to 273. Gemini did a good job at writing the tedious css inferring my designs.

i also started thinking about architecture. should the esp host everything? should i run another server? eventually i realized the esp doesn't actually have to do much. it just has to expose data. the browser can do almost all the heavy lifting. the esp becomes a little api.

then i thought about the control theory, and while a bang-bang controller should be enough.... i wanted pid. it was something i wanted to write from a long while, and perhaps will give me a warm-up for my active fin and sail stabilization in [accelerus](https://github.com/voidconsole/accelerus).  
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

then started fixing the details.

fixed timestep.

consistent units.

sampling every five hundred milliseconds.

computed derivative properly.

integral accumulation.

output limiting.

sliding ssr window.

safety cutoff.

at some point i realized i started asking "should integral even exist here?", "why does the controller request impossible values?", "should pid even be running when i'm far from the target?", "is the actuator a separate system?". those felt like much better questions, because they give answers that produce dramatically more insights.

by the end i (hope) built the foundation of a laboratory temperature controller. i have a thermocouple reading live temperatures over wifi in a clean dashboard, my own pid controller, a time-proportional ssr output, safety cutoffs, and i actually understand why each part exists instead of just copying code from somewhere.  
the next step is tuning it against a real hotplate and making it behave well.

and i have another insane idea, instead of just setting the temperature to a constant, i let the user input functions of temperature (elementary functions + trig & exponential for now), so the machine will try to match the function's output temperature at each input of time.  
\[and HENCE the name thermosynth\]

**Comment — July 31, 2026:** “PS: This is the first time i wrote a PID myself.”

```list type="issue" id=8227d2ec-dd08-4f58-8718-19b7ce353950
```