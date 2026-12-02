#!/usr/bin/python3

# Program to implement an eFinder (electronic finder)
# Copyright (C) 2025 Keith Venables.
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

import os
import sys
import math
import subprocess
import pigpio

led = pigpio.pi()
led.hardware_PWM(18,1,500000)
os.system("sudo chmod a+rwx -R /var/www/html/")
global radec
fault = ""
version = "2.3"

if len(sys.argv) > 1:
    print ('Killing running version')
    os.system('pkill -9 -f eFinder.py') # stops the autostart eFinder program running
from pathlib import Path
home_path = str(Path.home())
radec = ('%6.4f %+6.4f' % (0,0))

print ('Nexus eFinder','Version '+ version)
print ('Loading program')
import time
from PIL import Image, ImageDraw, ImageFont, ImageEnhance, ImageOps
import numpy as np
import Nexus_usb as NexusUsb
import Camera_Nexus
import servocat_usb
import tetra3
import csv
from io import BytesIO
if os.path.exists("/dev/ttyGS0"):
    nexusDevice = "/dev/ttyGS0"
    nexusBaudrate = 115200
    auxDevice = "/dev/ttyUSB0"
    auxBaudrate = 9600
else:
    nexusDevice = "/dev/ttyAMA3"
    nexusBaudrate = 115200
    auxDevice = "/dev/ttyUSB0"
    auxBaudrate = 9600

servocat = servocat_usb.ServoCat(auxDevice,auxBaudrate) 
t3 = tetra3.Tetra3("/home/efinder/Solver/t3_fov14_mag8.npz")

cam = (960,760,50.8,13.5)
expInc = 0.1 # sets how much exposure changes when using handpad adjust (seconds)
gainInc = 5 # ditto for gain
offset_str = "0,0"
hotspot = True
solve = testMode = keep = offset_flag = False
stars = peak = '0'
eTime = "9.9"
patch = np.zeros((32,32),dtype=np.uint8)
psfArray = np.zeros((32,32),dtype=np.uint8)
capArray = np.zeros((760,960),dtype=np.uint8)
np_image = np.zeros((760,960),dtype=np.float32)
fnt = ImageFont.truetype("/home/efinder/Solver/text.ttf",16)
frame = 0
hemi = 'N'
pwmInvert = 1000000

def logWrite(err):
    with open("/var/www/html/eFinderLog.txt", "a") as h:
        h.write(err+'\n')

def configRecover():
    global fault
    try:
        if os.path.exists(home_path + "/Solver/backup.config") == True:
            os.system('sudo cp /home/efinder/Solver/backup.config /home/efinder/Solver/eFinder.config')
            os.system("sudo chmod a+rwx /home/efinder/Solver/eFinder.config")
            logWrite("New default eFinder.config had to be created")
        else:
            fault = fault + "1"
            logWrite("backup.config needed but not found")
    except Exception as error:
        fault = fault + "1"
        logWrite(str(error))

def pixel2dxdy(pix_x, pix_y):  # converts a pixel position, into a delta angular offset from the image centre
    deg_x = (float(pix_x) - float(cam[0])/2) * float(cam[2]) / 3600  # in degrees
    deg_y = (float(cam[1])/2 - float(pix_y)) * float(cam[2]) / 3600
    return (deg_x, deg_y)

def dxdy2pixel(dx, dy): # converts offsets in arcseconds to pixel position
    pix_x = dx * 3600 / float(cam[2]) + float(cam[0])/2
    pix_y = float(cam[1])/2 - dy * 3600 / float(cam[2])
    return (pix_x, pix_y)

def capture():
    global capArray
    if testMode == True:
        if offset_flag == False:
            test = True
            offset = False
        else:
            test = False
            offset = True
    else:
        test = False
        offset = False
    capArray = camera.capture(test,offset,hemi)
    return capArray

def solveImage(img):
    global offset_flag, solve, eTime, firstStar, solution, cam, stars, peak, radec, pk
    start_time = time.time()
    print ("Started solving")
    np_image = np.asarray(img, dtype=np.float32)
    centroids = t3.get_centroids_from_image(np_image)  
    print ('centroids',len(centroids), '  peak',np.max(np_image))
    if len(centroids) < 15:
        print ("Bad image","only "+ str(len(centroids))," centroids")
        solve = False
        if keep:
            txt = "Bad image - " + str(len(centroids)) + " stars" + "    Exp = "+str(param['Exposure'])+ 's.   Gain = ' + str(param["Gain"])
            saveImage(img,txt)
        return
    stars = ('%4d' % (len(centroids)))
    pk = np.max(np_image)
    peak = ('%3d' % (np.max(np_image)))
    #print(centroids)
    solution = t3.solve_from_centroids(
                    centroids,
                    (760,960),
                    fov_estimate=float(cam[3]),
                    distortion=0.0,
                    target_pixel=target_px,
                    return_matches=True
                )
    #print(solution)
    elapsed_time = time.time() - start_time
    eTime = ('%2.2f' % (elapsed_time)).zfill(5)
    if solution['RA'] == None:
        print ("Not Solved",stars + " centroids", "")
        if keep:
            txt = "Not Solved - " + stars + " stars" + "    Exp = "+str(param['Exposure'])+ 's.   Gain = ' + str(param["Gain"])
            saveImage(img,txt)
        solve = False
        return
    firstStar = centroids[0]
    ra = solution['RA_target'][0]
    dec = solution['Dec_target'][0]
    radec = ('%6.4f %+6.4f' % (ra,dec))
    print ('RA,Dec',radec)
    if keep:
        txt = "Peak = "+ str(np.max(np_image)) + "   Stars = "+ str(int(centroids.size/2)) + "    Exp = "+str(param['Exposure'])+ 's.   Gain = ' + str(param["Gain"])
        saveImage(img,txt)
    solve = True
    
def measure_offset():
    global offset_str, offset_flag, offset, param, target_px
    offset_flag = True
    print ("started capture")
    solveImage(capture())
    #if solve == False:
    #    print ("solve failed")
    #    return ("fail")
    tempExp = float(param['Exposure'])
    while float(pk) > 255:
        solveImage(capture())
        tempExp = tempExp * 0.75
        camera.set(tempExp, param["Gain"])
    camera.set(param['Exposure'], param["Gain"])
    if solve == False:
        print ("solve failed")
        return ("fail")
    scope_x = firstStar[1]
    scope_y = firstStar[0]
    offset = firstStar
    target_px = np.array([offset], dtype=np.float64)
    d_x, d_y = pixel2dxdy(scope_x, scope_y)
    param["d_x"] = "{: .2f}".format(float(60 * d_x))
    param["d_y"] = "{: .2f}".format(float(60 * d_y))
    save_param()
    offset_str = ('%1.3f,%1.3f' % (d_x,d_y))
    hipId = str(solution['matched_catID'][0]).strip('[]')
    name = secondname = ""
    with open(home_path+'/Solver/starnames.csv') as csvfile:
            reader = csv.reader(csvfile, delimiter=',')
            for row in reader:
                nam = row[0].strip()
                hip = row[1]
                print(str(row[1]),hipId)
                if str(row[1]) == hipId:
                    hipId = hip
                    name = nam
                    if len(row[2].strip())==0:
                        secondname = ""
                    else:
                        secondname = " ("+row[2].strip()+")"
                    break       
    print (name + ', HIP ' + hipId)
    offset_flag = False
    return(name+secondname+',HIP'+hipId+','+offset_str)

def saveImage(array,txt):
    global frame, keep
    frame +=1
    img = Image.fromarray(array)
    img2 = ImageEnhance.Contrast(img).enhance(5)
    img2 = img2.rotate(angle=180)
    img3 = ImageDraw.Draw(img2)
    txt = txt + "      Frame " + str(frame)
    img3.text((70,5), txt, font = fnt, fill='white')
    img2 = ImageOps.expand(img2,border=5,fill='red')
    img2 = img2.save('/home/efinder/Solver/images/capture.jpg')
    if frame > 99:
        keep = False
        frame = 0
        nexus.write(':IS0#')

def ctlSaveImage(f):
    global keep, frame
    if f == '1':
        keep = True
        return '1'
    else:
        keep = False
        frame = 0
        return "0"

def go_solve():
    solveImage(capture())
    if solve == True:
        print ("Solved")
        return('1')
    else:
        print ("Not Solved")
        return('0')

def reset_offset():
    global param, offset, offset_str, target_px
    param["d_x"] = 0
    param["d_y"] = 0
    offset = (float(cam[1])/2, float(cam[0])/2) # default centre of the image
    target_px = np.array([offset], dtype=np.float64)
    offset_str = ('%1.3f,%1.3f' % (float(param["d_x"])/60, float(param["d_y"])/60))
    save_param()
    return('1')

def save_param():
    with open(home_path + "/Solver/eFinder.config", "w") as h:
        for key, value in param.items():
            h.write("%s:%s\n" % (key, value))

def adjExp(i): #manual
    global param
    param['Exposure'] = ('%.1f' % (float(param['Exposure']) + i*expInc))
    if float(param['Exposure']) < 0:
        param['Exposure'] = '0.1'
    exp = ('%.1f' % float((param['Exposure'])))
    save_param()
    camera.set(float(param["Exposure"]),param["Gain"])
    return str(exp)

def adjGain(i): #manual
    global param
    param['Gain'] = ('%.1f' % (float(param['Gain']) + i*gainInc))
    if float(param['Gain']) < 0:
        param['Gain'] = '5'
    elif float(param['Gain']) > 50:
        param['Gain'] = '50'
    gain = ('%3.1f' % (float(param['Gain'])))
    camera.set(float(param["Exposure"]),param["Gain"])
    save_param()
    return str(gain)

def doFocus(x):
    global solve, patch, psfArray, peak, stars
    imgf = capture()
    np_image = np.asarray(imgf, dtype=np.float32)
    n_image = np.asarray(imgf, dtype=np.uint8)
    img2 = Image.fromarray(n_image)
    img2 = ImageEnhance.Contrast(img2).enhance(5)
    img2 = img2.rotate(angle=180)
    img2 = ImageOps.expand(img2,border=5,fill='red')
    img2 = img2.save('/home/efinder/Solver/images/capture.jpg')
    centroids = t3.get_centroids_from_image(np_image)
    if centroids.size < 1: 
        print ('No stars found','','')
        solve = False
        stars = '0'
        peak = '0'
        patch = np.zeros((32,32),dtype=np.uint8)
        psfArray = np.zeros((32,32),dtype=np.uint8) 
        if x == 1:
            return('0')
        return
    stars = str(len(centroids))
    peak = ('%3d' % (np.max(np_image)))
    solve = True
    w=16
    x1=int(centroids[0][0]-w)
    x2=int(centroids[0][0]+w)
    if x1 < 0:
        x1 = 0
        x2 = 2 * w
    elif x2 > 760:
        x2 = 760
        x1 = 760 - (2 * w)
    y1=int(centroids[0][1]-w)
    y2=int(centroids[0][1]+w)
    if y1 < 0:
        y1 = 0
        y2 = 2 * w
    elif y2 > 960:
        y2 = 960
        y1 = 960 - (2 * w)
    patch = n_image[x1:x2,y1:y2] # 32x32 array of star
    print('patch',patch)
    img_supersample = Image.new("L",(32*8,32*8))
    shape=[]
    for h in range (x1,x2):
        shape.append(((h-x1)*8,int((255-np_image[h][y1+w]))))
    draw = ImageDraw.Draw(img_supersample)
    draw.line(shape,fill="white",width=8,joint="curve")
    shape=[]
    for h in range (y1,y2):
        shape.append(((h-y1)*8,int((255-np_image[x1+w][h]))))
    draw = ImageDraw.Draw(img_supersample)
    draw.line(shape,fill="white",width=8,joint="curve")
    psfPlot = img_supersample.resize((32, 32), Image.Resampling.LANCZOS)
    psfArray = np.asarray(psfPlot, dtype=np.uint8) # 32x32 PSF np.array
    print('PSF',psfArray)
    if x == 1:
        return('1')

def setExp(a):
    global param
    param["Exposure"] = float(a)
    save_param()
    camera.set(float(a),param["Gain"])
    return '1'

def getAutoExp():
    expAuto = float(param["Exposure"])
    camera.set(expAuto,param["Gain"])
    np_image = capture()
    while True:
        pk = np.max(np_image)
        centroids = t3.get_centroids_from_image(np_image)
        print ('%4d %s   %3d %s ' % (len(centroids),"stars",pk,"peak signal"))
        if len(centroids) < 20:
            expAuto = expAuto * 2
            camera.set(expAuto,param["Gain"])
            np_image = capture()
        elif len(centroids) > 50 and pk > 250:
            expAuto = int((expAuto / 2) * 10)/10
            camera.set(expAuto,param["Gain"])
            np_image = capture()
        else:
            break
    return (str(expAuto))
            

def flipTestMode(mode,s):
    global testMode, hemi
    testMode = mode
    print('s',s)
    if s == 'TS#' or s == 'TSN#':
        hemi = 'N'
        print('North')
    elif s == 'TSS#':
        hemi = 'S'
        print('South')
    return('1')

def array_to_bytes(x: np.ndarray) -> bytes:
    np_bytes = BytesIO()
    np.save(np_bytes, x, allow_pickle=True)
    return np_bytes.getvalue()[128:]

def getScopeAlt():
    print('getting scope Alt')
    try:
        alt = bno.getAlt()
        alt = ('%2d' % (alt))
        print('scope alt',alt)
    except:
        print ('No accelerometer')
        alt = '-2'
    return alt

def checkWifiCon(con):
    cmd = ['nmcli'] + ['con'] + ['show'] + ['--active']
    result = subprocess.run(cmd,capture_output=True,text=True)
    if con in str(result.stdout):
        return True
    else:
        return False
    
def checkWifi(con):
    cmd = ['nmcli'] + ['radio'] + ['wifi']
    result = subprocess.run(cmd,capture_output=True,text=True)
    if con in str(result.stdout):
        return True
    else:
        return False
    
def setWifi(msg):
    global hotspot
    if msg == "":
        if checkWifi('enabled'):
            reply = '1'
        else:
            reply = '0'
        if checkWifiCon('Hotspot'):
            reply = reply + '1'
        else:
            reply = reply + '0'
        return reply
    elif msg == "0":
        try:
            if checkWifi('enabled') == False:
                os.system('sudo nmcli radio wifi on')
                time.sleep(1)
            os.system('sudo nmcli conn up preconfigured')
            param["wifi"] = "Infra"
            save_param()
            hotspot = False
            return '1'
        except:
            logWrite(str(error))
    elif msg == '1':
        try:
            if checkWifi('enabled') == False:
                os.system('sudo nmcli radio wifi on')
                time.sleep(1)
            os.system('sudo nmcli con up Hotspot')
            param["wifi"] = "Hotspot"
            save_param()
            hotspot = True
            return '1'
        except:
           logWrite(str(error))
    else:
        return '0'

def wifiOnOff(msg):
    if msg == '0':
        os.system('sudo nmcli radio wifi off')
        param["wifi"] = "Off"
        save_param()
        print('wifi off')
    else:
        os.system('sudo nmcli radio wifi on')
        print('wifi on')
    return "1"
    
def configHotspotWifi(msg):
    global hotspot
    try:
        os.system("sudo nmcli con delete Hotspot")
    except:
        pass
    sid,pswd = msg.split(" ")
    ssid = 'efinder'+sid
    os.system("sudo nmcli dev wifi hotspot ssid '"+ ssid +"' password '" + pswd + "'")
    os.system("sudo nmcli con modify Hotspot connection.autoconnect yes")
    setWifi('1')
    hotspot = True
    return '1'

def configInfraWifi(msg):
    global hotspot
    try:
        os.system("sudo nmcli con delete preconfigured")
    except:
        pass
    sid,pswd = msg.split(" ")
    os.system("sudo nmcli device wifi")
    os.system("sudo nmcli c add type wifi con-name 'preconfigured' ifname wlan0 ssid '" + sid + "'")
    os.system("sudo nmcli c modify 'preconfigured' wifi-sec.key-mgmt wpa-psk wifi-sec.psk '" + pswd + "'")
    os.system("sudo nmcli con modify 'preconfigured' connection.autoconnect no")
    hotspot = False
    return '1'

def setLED(b):
    global param,led,pwmInvert
    if b != "":
        led_duty_cycle = int(b) * 10000
        led.hardware_PWM(18,200,abs(pwmInvert - led_duty_cycle))
        param["LED"] = int(b)
        save_param()
    return str(param["LED"])

def readConfig():
    global param
    with open(home_path + "/Solver/eFinder.config") as h:
        for line in h:
            line = line.strip("\n").split(":")
            try:
                param[line[0]] = str(line[1])
            except:
                pass
        print(param,len(param))

# main code starts here

with open("/var/www/html/eFinderLog.txt", "w") as h:
    h.write('eFinder v' + version + ' errors on boot:\n')
    
result = subprocess.run(["cat","/sys/firmware/devicetree/base/model"],capture_output=True, text=True)
res = str(result.stdout)
print ('Pi model',res)

param = dict()
try:
    if os.path.exists(home_path + "/Solver/eFinder.config") == False:
        print('eFinder.config not found')
        configRecover()

    readConfig()
    try:
        if len(param) != float(param["check"]):
            print("bad config file")
            configRecover()
            print("New copy made from backup")
            readConfig()
    except:
        print("check parameter missing in config file")
        configRecover()
        print("New copy made from backup")
        readConfig()
         
except Exception as error:
    fault = fault + "1"
    logWrite(str(error))
    print(str(error))

if param["Camera"].lower() == "rpi":
    try:
        camera = Camera_Nexus.Camera("RPI")
        camera.set(float(param["Exposure"]),param["Gain"])
        cam = param["Cam"].split(",") 
    except Exception as error:
        logWrite(str(error))
        fault = fault + "3"
elif param["Camera"].lower() == "imx335":
    try:
        camera = Camera_Nexus.Camera("IMX335")
        camera.set(float(param["Exposure"]),param["Gain"])
        cam = param["Cam"].split(",")
    except Exception as error:
        logWrite(str(error))
        fault = fault + "3"
else:
    logWrite("Camera type not recognised in eFinder.config")
    fault = fault + "3"

      
pix_x, pix_y = dxdy2pixel(float(param["d_x"])/60, float(param["d_y"])/60)
offset_str = ('%1.3f,%1.3f' % (float(param["d_x"])/60, float(param["d_y"])/60))
offset = (pix_y, pix_x) 
target_px = np.array([offset], dtype=np.float64)
print('offset',target_px)

cmd = {
    "PS" : "nexus.write(':PS'+go_solve()+'#')",
    "OF" : "nexus.write(':OF'+measure_offset()+'#')",
    "FS" : "nexus.write(':FS'+doFocus(1)+'#')",
    "GP" : "nexus.writeBytes(':GP',array_to_bytes(psfArray))",
    "GI" : "nexus.writeBytes(':GI',array_to_bytes(patch))",
    "GR" : "nexus.write(':GR'+radec+'#')",
    "TS" : "nexus.write(':TS'+flipTestMode(True,msg[1:])+'#')",
    "TO" : "nexus.write(':TO'+flipTestMode(False,' ')+'#')",
    "GV" : "nexus.write(':GV'+version+'#')",
    "GO" : "nexus.write(':GO'+offset_str+'#')",
    "SO" : "nexus.write(':SO'+reset_offset()+'#')",
    "GS" : "nexus.write(':GS'+str(stars)+'#')",
    "Gs" : "nexus.write(':Gs'+str(stars)+'#')",
    "GK" : "nexus.write(':GK'+str(peak)+'#')",
    "Gt" : "nexus.write(':Gt'+eTime+'#')",
    "SE" : "nexus.write(':SE'+adjExp(float(msg[3:5]))+'#')",
    "SG" : "nexus.write(':SG'+adjGain(float(msg[3:5]))+'#')",
    "SX" : "nexus.write(':SX'+setExp(msg.strip('#')[3:])+'#')",
    "GX" : "nexus.write(':GX'+getAutoExp()+'#')",
    "GA" : "nexus.write(':GA'+getScopeAlt()+'#')",
    "SB" : "nexus.write(':SB'+setLED(msg.strip('#')[3:])+'#')",
    "SW" : "nexus.write(':SW'+setWifi(msg.strip('#')[3:])+'#')",
    "SH" : "nexus.write(':SH'+configHotspotWifi(msg.strip('#')[3:])+'#')",
    "SI" : "nexus.write(':SI'+configInfraWifi(msg.strip('#')[3:])+'#')",
    "SQ" : "nexus.write(':SQ'+wifiOnOff(msg.strip('#')[3:])+'#')",
    "IS" : "nexus.write(':IS'+ctlSaveImage(msg.strip('#')[3:])+'#')"
}

try:
    nexus = NexusUsb.Nexus(nexusDevice,nexusBaudrate)
except Exception as error:
    fault = fault + "5"
    logWrite(str(error))
        
if fault == "":
    # implement wifi settings as per eFinder.config
    try:
        if param["wifi"].lower() == "infra":
            os.system('sudo nmcli conn up preconfigured')
            hotspot = False
        elif param["wifi"].lower() == "off":
            os.system('sudo nmcli radio wifi off')
        else:
            if checkWifiCon('Hotspot') == False:
                setWifi('1')
    except Exception as error:
        fault = fault + "4"
        version = version + "(" + fault + ")"
        logWrite(str(error))
        print ('Error',error) 
else:
    version = version + "(" + fault + ")"
    setWifi('1') # sets wifi to Hotspot state and updates param and hotspot variable
    
try:
    import bno_alt
    bno = bno_alt.IMU()
except Exception as error:
    logWrite("No IMU found")


led_duty_cycle = int(float(param["LED"])) * 10000
led.hardware_PWM(18,200,abs(pwmInvert - led_duty_cycle))

waiter = 0
watch = True

while True:
    if watch:
        waiter +=1
        if waiter > 50:
            print('starting eFinder Live mode')
            led.hardware_PWM(18,200,0)
            led.stop()
            logWrite('Starting live mode')
            subprocess.Popen(["/home/efinder/venv-efinder/bin/python","/home/efinder/Solver/eFinder_mini.py"])
            sys.exit(0)
    
    msg = nexus.scan()
    if msg != None:
        watch = False
        print ('received from Nexus',msg)
        if msg[1:3] == 'SC' and servocat.isAuxOpen():
            servocat.write(msg[3:].strip('#'))
        else:
            try:
                exec(cmd[msg[1:3]])
            except Exception as error:
                nexus.write(':EF'+str(error)+'#')
                fault = fault + "6"
                logWrite(str(error))
                print ('Error',error) 
    
    if servocat.isAuxOpen():
        sct = servocat.scan()
        if sct != None:
            print ('received from ServoCat',msg)
            nexus.write(':SC'+sct+'#')
    
    time.sleep(0.05) 