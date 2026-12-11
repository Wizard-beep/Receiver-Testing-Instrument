# Receiver-Testing-Instrument
Its a testing instrument which basically tests whether the balanced armature receiver is working fine or not. It is very useful in quality check or bulk produciton of any kind of audio wearables using these receivers

I have used TLV320AIC2104 as a CODEC along with ESP32, audio data is given using I2S and register configurations are set using I2C interfaces. 
Sine wave tone is used to measure the frequency response of the receiver.
EM273 is used as a microphone which captures the output of the receiver placed for testing in a 2CC coupler.
Well i have used 2CC coupler cause that was ideal testing condition for these receiver applications, 2CC coupler replicates the human ear canal and thats what usually is used along with different sizes of tubes on it which varies, however the coupler stays ideal in any receiver testing.
The user have to input the frequency values which must be tested and could be used to compare whether the receiver is fine, it will basically show the status of every frequency whether the frequency is passed or failed by the component.
The tolerance is of -3 to +3dB for tone playing. I could have used DDS algorithm and its the most efficient algorithm to play pure tone sweeps for a setup like this but i just produced the sweep by the putting the values directly in the CODEC.
I have made CPP software which i converted from the python cause most of the calculations are going in it, used IMGUI for UI and faster application in CPP instead of python but you can make your own any interface for using it.

Coming to its hardware, i've designed a 4 layer board with isolated analog and digital ground. The board was designed by the symmetry of the CODEC's pinout as per my understanding. I have isolated analog and digital components from eachother and its powered using type-C.
I have tried to design to get the least noise board by managing a proper power flow which starts from the bottom and whole flow end up there only by making a single lobe as per my imagination...


