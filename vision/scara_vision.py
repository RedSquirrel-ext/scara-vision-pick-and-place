import numpy as np
import cv2 
import serial
import time
import math

##set up cam ans serial
cap = cv2.VideoCapture(1) #set a variable to hold the video from the webcam #? 0,1,2,3
ser = serial.Serial()
ser.baudrate = 9600
ser.port = 'COM3'  # Update this to your specific port

### Conversion factors and transformation matrix setup
x = 22.0 #width of the view in cm
y = 14.7  #height of the view in cm
cm_to_pixel_x = x/640
cm_to_pixel_y = y/480

# --- Define rotation angles in degrees ---
theta_z_deg = 3  ## angle of skew for camera alignment
theta_y_deg = 180

# --- Convert to radians ---
theta_z = np.deg2rad(theta_z_deg)
theta_y = np.deg2rad(theta_y_deg)

# --- Rotation about Z-axis ---
Rz = np.array([
    [np.cos(theta_z), -np.sin(theta_z), 0],
    [np.sin(theta_z),  np.cos(theta_z), 0],
    [0,               0,               1]
])

# --- Rotation about Y-axis ---
Ry = np.array([
    [ np.cos(theta_y), 0, np.sin(theta_y)],
    [ 0,               1, 0],
    [-np.sin(theta_y), 0, np.cos(theta_y)]
])

# --- Combined rotation matrix (first Z, then Y) ---
RO_C = Ry @ Rz

##displacment from cam to robot origin in cm
Dx = 11.3 
Dy = 4.8
Dz = 0


DO_C = [[Dx], [Dy], [Dz]] #point in object coordinates
HO_C = np.concatenate((RO_C,DO_C),1)
HO_C = np.concatenate((HO_C,[[0,0,0,1]]),0) #homogeneous transformation matrix from object to camera coordinates

## Get the background image gray scale
while True:
    _, frame = cap.read() #read the video frame by frame

    gray_image_1 = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    # to show frame picture in a window with the title 'frame'
    cv2.imshow('background', gray_image_1) #show the gray scale image in a window called 'background'

    time.sleep(5)  # wait for 2 seconds before capturing the background

    while (1):
    
        ##get image after object is in frame

        _, frame = cap.read() #read the video frame by frame

        # converting first image from RGB to GRAY scale
    
        gray_image_2 = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    
        cv2.imshow('foreground', gray_image_2) #show the gray scale image in a window called 'current frame'

        Difference = np.absolute(np.matrix(np.int16(gray_image_1)) - np.matrix(np.int16(gray_image_2)))

        Difference[Difference > 255] = 255
        Difference = np.uint8(Difference)
        Saved_diff = Difference
        cv2.imshow('Saved Difference', Saved_diff) #show the gray scale image in a window called 'Saved Difference'

        # Thresholding the difference image filters out small differences
        BW = Difference
        BW[BW<=110] = 0
        BW[BW>110] = 255

        column_sum = np.matrix(np.sum(BW,0))
        column_number = np.matrix(np.arange(640))
        column_mult = np.multiply(column_sum,column_number)
        column_total = np.sum(column_mult)
        total_total = np.sum(np.sum(BW))
        BW_column_location = column_total / total_total
        BW_column_location = np.nan_to_num(BW_column_location, nan=0)

        X_location = BW_column_location * cm_to_pixel_x

        print('Difference column ("X") location: ', X_location)

        row_sum = np.matrix(np.sum(BW,1))
        row_sum = row_sum.transpose()
        row_number = np.matrix(np.arange(480))
        row_mult = np.multiply(row_sum,row_number)
        row_total = np.sum(row_mult)
        BW_row_location = row_total / total_total
        BW_row_location = np.nan_to_num(BW_row_location, nan=0)

        Y_location = BW_row_location * cm_to_pixel_y

        print('Difference row ("Y") location: ', Y_location)

        #transform coordinates
        PC = [[X_location],[Y_location],[0],[1]] #point in camera coordinates
        PO = np.dot(HO_C,PC) #point in object coordinates
        X_BaseFrame = PO[0]
        Y_BaseFrame = PO[1]

        X_BaseFrame = np.round(X_BaseFrame,3)
        Y_BaseFrame = np.round(Y_BaseFrame,3)
        print('Object "x" location in cm: ', X_BaseFrame)
        print('Object "y" location in cm: ', Y_BaseFrame)

        colore = (255,255,255) #white color in BGR
        thickness = 1

        diff_x_location = np.uint16(BW_column_location)
        diff_y_location = np.uint16(BW_row_location)

        BW = cv2.line(BW, (diff_x_location, 0), (diff_x_location, 480), colore, thickness)
        BW = cv2.line(BW, (0, diff_y_location), (640, diff_y_location), colore, thickness)

        #adding image table
        difference_text = 'Cockerham - BW with Center'
        unit_Test = f"x: {X_BaseFrame}, y: {Y_BaseFrame}"
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_size = 0.8
        font_thickness = 2
        x,y = 10,20

        BW = cv2.putText(BW, difference_text, (x,y), font, font_size, colore, font_thickness)
        BW = cv2.putText(BW, unit_Test, (x,50), font, font_size, colore, font_thickness)

        cv2.imshow('Difference w/ center & Threshhold', BW) #show the gray scale image in a window called 'Difference'

        #####################################################################################
        k = cv2.waitKey(5) #wait for 5 milliseconds

        if k == 27:
            break

    ser.open()
    number = bytearray([101]) # range 0-255
    ser.write(number)
    ser.close()

    ##send coordinates to robot
    offset_number = 46 # for number from -10 to 245 change for bigger number?
    place_Number = 100

    X_int = float(X_BaseFrame)
    Y_int = float(Y_BaseFrame)

    #prep X value
    X_BaseFrame_NoNeg = X_int + offset_number
    x_base = X_BaseFrame_NoNeg
    rounded_x = round(x_base, 3)  # round to 3 decimal places 
    whole_x = int(rounded_x)
    decimal_x = rounded_x - whole_x
    decimal_x = decimal_x * place_Number
    decimal_x = math.trunc(decimal_x)     

    #prep Y value
    Y_BaseFrame_NoNeg = Y_int + offset_number
    y_base = Y_BaseFrame_NoNeg
    rounded_y = round(y_base, 3)  # round to 3 decimal places 
    whole_y = int(rounded_y)
    decimal_y = rounded_y - whole_y
    decimal_y = decimal_y * place_Number
    decimal_y = math.trunc(decimal_y)  

    #send X whole
    ser.open()
    ser.write(bytearray([whole_x]))
    ser.close()
    time.sleep(2)  # wait for 2 seconds to ensure the command is processed
    #send X decimal
    ser.open()
    ser.write(bytearray([decimal_x]))
    ser.close()
    time.sleep(2)  # wait for 2 seconds to ensure the command is processed
    #send Y whole
    ser.open()
    ser.write(bytearray([whole_y]))
    ser.close()
    time.sleep(2)  # wait for 2 seconds to ensure the command is processed
    #send Y decimal
    ser.open()
    ser.write(bytearray([decimal_y]))
    ser.close()
    time.sleep(5)  # wait for 5 seconds to ensure the command is processed

    ## Final check loop
    #while (1):
    #    _, frame = cap.read() #read the video frame by frame
    #
    #    check_image = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    #
    #    check_image = cv2.line(check_image, (diff_x_location, 0), (diff_x_location, 480), (0,0,0), thickness)
    #    check_image = cv2.line(check_image, (0, diff_y_location), (640, diff_y_location), (0,0,0), thickness)
    #    check_image = cv2.putText(check_image, unit_Test, (x,y), font, font_size, (0,0,0), font_thickness)
    #
    #    cv2.imshow('Final Check Image', check_image) #show the gray scale image in a window called 'Final Check Image'
    #
    #    k = cv2.waitKey(5) #wait for 5 milliseconds
    #    if k == 27:
    #        break
    time.sleep(44)  # wait for 25 seconds to ensure the command is processed

    cv2.destroyAllWindows() #destroy all the windows we created