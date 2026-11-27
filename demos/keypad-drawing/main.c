/* ========================================
 * SCARA keypad shape drawing: keys 1/2/3 draw a square, triangle or circle (PSoC 5LP).
 *
 * Copyright (c) 2026 Michael Cockerham
 * SPDX-License-Identifier: MIT
 * ========================================
*/

//Michael Cockerham
//
//      TASK LIST
//    - make marker move up and down
//    - using pin pad select
//        - shape square, triangle, or circle
//        - select length | 1 to 4 centimeters on the sides of the square |or| right-triangle 1 to 3 centimeters radius|
//        - select speed | ranging from 1 to 4 cm/sec.
//    - Input guide and results are displayed on an LCD screen.
//    - There is error-checking for incorrect inputs. (dont know exacly what it wants)
//    - The drawing arm is out of the way in the specified location (far right).
//    - Able to repeat the cycle after each new input without requiring a system reset.
//    - No marks or lines should be made between the home location and where the shape is drawn.


#include <project.h>
#include <math.h>
#include <string.h>

/* ============================================================
   NOTE 1: old code to setup servos 
   This code should not need any changes
   ============================================================ */
int ThetaOne(float Angle)
{
    int min_comp = 1400;
    int max_comp = 7100;
    int min_angle = 0;
    int max_angle = 180;

    return ((max_comp - min_comp) / (max_angle - min_angle)) *
           (Angle - min_angle) + min_comp;
}

int ThetaTwo(float Angle)
{
    int min_comp = 1400;
    int max_comp = 7100;
    int min_angle = -90;
    int max_angle = 90;

    return ((max_comp - min_comp) / (max_angle - min_angle)) *
           (Angle - min_angle) + min_comp;
}

float AngleOne;
float AngleTwo;

/* ============================================================
   NOTE 2: moveLine()
   Draws a straight line of a given length (cm) in a given
   direction (dx, dy). Uses distance integration.
   ============================================================ */
void moveLine(float length, float speed, float dx, float dy)
{
    float dt = 0.01;          // 10 ms
    float distance = 0.0;

    /* Normalize direction vector */
    float mag = sqrt(dx*dx + dy*dy);
    dx /= mag;
    dy /= mag;

    /* Convert direction into Cartesian velocities */
    float xdot = speed * dx;
    float ydot = speed * dy;

    while(distance < length)
    {
        /* Convert joint angles to radians */
        float t1 = AngleOne * 3.14159 / 180.0;
        float t2 = AngleTwo * 3.14159 / 180.0;

        /* Link lengths */
        float a2 = 7.6;
        float a4 = 8.2;

        /* Jacobian */
        float J11 = (-a4*sin(t1)*cos(t2) - a4*cos(t1)*sin(t2) - a2*sin(t1));
        float J12 = (-a4*sin(t1)*cos(t2) - a4*cos(t1)*sin(t2));
        float J21 = ( a4*cos(t1)*cos(t2) - a4*sin(t1)*sin(t2) + a2*cos(t1));
        float J22 = ( a4*cos(t1)*cos(t2) - a4*sin(t1)*sin(t2));

        /* Inverse Jacobian */
        float det = (J11*J22 - J12*J21);
        float J11_inv =  ( J22 / det);
        float J12_inv = (-J12 / det);
        float J21_inv = (-J21 / det);
        float J22_inv =  ( J11 / det);

        /* Joint velocities (rad/s) */
        float t1dot = J11_inv*xdot + J12_inv*ydot;
        float t2dot = J21_inv*xdot + J22_inv*ydot;

        /* Convert to degrees per second */
        t1dot = t1dot * 180.0 / 3.14159;
        t2dot = t2dot * 180.0 / 3.14159;

        /* Integrate joint angles */
        AngleOne += t1dot * dt;
        AngleTwo += t2dot * dt;

        /* Send PWM commands */
        PWM_1_WriteCompare1(ThetaOne(AngleOne));
        PWM_1_WriteCompare2(ThetaTwo(AngleTwo));

        /* Update distance traveled */
        distance += speed * dt;

        CyDelay(10);
    }
}

/* ============================================================
   NOTE 3: drawCircle_poly()
   Draws a circle using many tiny straight segments.
   Uses polygon approximation.
   ============================================================ */
void drawCircle_poly(float radius, float speed)
{
    int N = 120;  // number of segments (higher = smoother)
    float circumference = 2.0 * 3.14159 * radius;
    float seg_length = circumference / (float)N;
    float dphi = 2.0 * 3.14159 / (float)N;

    float phi = 0.0;

    for(int i = 0; i < N; i++)
    {
        float dx = cos(phi);
        float dy = sin(phi);

        moveLine(seg_length, speed, dx, dy);

        phi += dphi;
    }
}

/* ============================================================
   NOTE 4: drawShape()
   Calls moveLine() or drawCircle_poly() depending on shape.
   length = side length for square/triangle
   length = radius for circle
   ============================================================ */
void drawShape(char* shape, float length, float speed)
{
    if(strcmp(shape, "square") == 0)
    {
        moveLine(length, speed,  1,  0);
        moveLine(length, speed,  0,  1);
        moveLine(length, speed, -1,  0);
        moveLine(length, speed,  0, -1);
    }
    else if(strcmp(shape, "triangle") == 0)
    {
        moveLine(length, speed,  1.0,  0.0);
        moveLine(length, speed, -0.5,  0.8660254);
        moveLine(length, speed, -0.5, -0.8660254);
    }
    else if(strcmp(shape, "circle") == 0)
    {
        float radius = length;
        drawCircle_poly(radius, speed);
    }
}

/* ============================================================
   NOTE 5: getKeypad()
   Gets the keypad inputs
   ============================================================ */
char getKeypad()
{
    char key = 0;

    while(key == 0)
    {
        // COLUMN 1
        Col_1_Write(1); Col_2_Write(0); Col_3_Write(0);
        if(Row_1_Read()) key = '1';
        else if(Row_2_Read()) key = '4';
        else if(Row_3_Read()) key = '7';
        else if(Row_4_Read()) key = '*';
        Col_1_Write(0);

        // COLUMN 2
        Col_2_Write(1);
        if(Row_1_Read()) key = '2';
        else if(Row_2_Read()) key = '5';
        else if(Row_3_Read()) key = '8';
        else if(Row_4_Read()) key = '0';
        Col_2_Write(0);

        // COLUMN 3
        Col_3_Write(1);
        if(Row_1_Read()) key = '3';
        else if(Row_2_Read()) key = '6';
        else if(Row_3_Read()) key = '9';
        else if(Row_4_Read()) key = '#';
        Col_3_Write(0);

        CyDelay(40);
    }

    return key;
}

/* ============================================================
   NOTE 6: getUserInputs
   Makes user inputs into a shape, speed, size
   ============================================================ */
void getUserInputs(char* shapeOut, float* lengthOut, float* speedOut)
{
    char key;
    float length = 0;
    float speed  = 0;

    /* ============================
       SHAPE SELECTION
       ============================ */
    LCD_Char_1_ClearDisplay();
    LCD_Char_1_PrintString("Select Shape:");
    LCD_Char_1_Position(1,0);
    LCD_Char_1_PrintString("1 Sq 2 Tri 3 Cir");

    key = getKeypad();

    if(key == '1') strcpy(shapeOut, "square");
    else if(key == '2') strcpy(shapeOut, "triangle");
    else if(key == '3') strcpy(shapeOut, "circle");
    else strcpy(shapeOut, "square");

    CyDelay(300);
    LCD_Char_1_ClearDisplay();


    /* ============================
       SIZE SELECTION
       ============================ */
    LCD_Char_1_PrintString("Select Size 1-4");
    LCD_Char_1_Position(1,0);
    LCD_Char_1_PrintString("Circle max=3");

    key = getKeypad();

    if(key >= '1' && key <= '4')
        length = (float)(key - '0');

    if(strcmp(shapeOut,"circle")==0 && length > 3.0)
        length = 3.0;

    CyDelay(300);
    LCD_Char_1_ClearDisplay();


    /* ============================
       SPEED SELECTION
       ============================ */
    LCD_Char_1_PrintString("Speed 1-4 cm/s");
    LCD_Char_1_Position(1,0);
    LCD_Char_1_PrintString("Press key...");

    key = getKeypad();

    if(key >= '1' && key <= '4')
        speed = (float)(key - '0');

    CyDelay(300);
    LCD_Char_1_ClearDisplay();


    /* ============================
       OUTPUT VALUES
       ============================ */
    *lengthOut = length;
    *speedOut  = speed;

    LCD_Char_1_PrintString("Inputs OK");
    CyDelay(500);
}


/* ============================================================
   MAIN PROGRAM
   ============================================================ */
int main(void)
{
    CyGlobalIntEnable;
    PWM_1_Start();
    LCD_Char_1_Start();
    LCD_Char_1_ClearDisplay();

    

    /* ============================================
       MAIN LOOP 
       ============================================ */
    while(1)
    {
        char shape[10];
        float length = 0;
        float speed  = 0;
        down_Write(1);
        up_Write(1);
        
        /* ============================================
            INITIAL HOME POSITION
           ============================================ */
        PWM_1_WriteCompare1(ThetaOne(0));
        PWM_1_WriteCompare2(ThetaTwo(0));
        CyDelay(2000);
        
        /* ----------------------------------------
           GET USER INPUTS FROM KEYPAD
           ---------------------------------------- */
        getUserInputs(shape, &length, &speed);

        /* ----------------------------------------
           MOVE ARM TO START POSITION
           ---------------------------------------- */
        AngleOne = 5.0;
        AngleTwo = 105.0;

        PWM_1_WriteCompare1(ThetaOne(AngleOne));
        PWM_1_WriteCompare2(ThetaTwo(AngleTwo));
        CyDelay(1500);
        
        /* ----------------------------------------
           MOVE PEN TO DRAW POSITION
           ---------------------------------------- */
        down_Write (0);
        CyDelay(800);
        down_Write (1);
        CyDelay(1000);
        
        /* ----------------------------------------
           LCD: START DRAWING
           ---------------------------------------- */
        LCD_Char_1_ClearDisplay();
        LCD_Char_1_PrintString("Drawing:");
        LCD_Char_1_Position(1,0);
        LCD_Char_1_PrintString(shape);
        CyDelay(800);

        /* ----------------------------------------
           DRAW THE SHAPE
           ---------------------------------------- */
        drawShape(shape, length, speed);

        /* ----------------------------------------
           MOVE PEN TO HOME POSITION
           ---------------------------------------- */
        CyDelay(1000);
        up_Write (0);
        CyDelay(1000);
        up_Write (1);
        CyDelay(1000);
        /* ============================================
            INITIAL HOME POSITION
           ============================================ */
        PWM_1_WriteCompare1(ThetaOne(0));
        PWM_1_WriteCompare2(ThetaTwo(0));
        
        
        /* ----------------------------------------
           LCD: DONE
           ---------------------------------------- */
        LCD_Char_1_ClearDisplay();
        LCD_Char_1_PrintString("Done!");
        LCD_Char_1_Position(1,0);
        LCD_Char_1_PrintString("Press any key");
        
        getKeypad();  // wait for user to continue
        CyDelay(300);

        LCD_Char_1_ClearDisplay();
    }
}



