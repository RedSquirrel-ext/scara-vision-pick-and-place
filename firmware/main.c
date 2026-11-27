/* ========================================
 * SCARA pick-and-place firmware: UART target input, 2-link inverse kinematics, PWM servo control (PSoC 5LP).
 *
 * Copyright (c) 2026 Michael Cockerham
 * SPDX-License-Identifier: MIT
 * ========================================
*/
#include "project.h"
#include <stdio.h>
#include "math.h"

uint8 ReadByteBlocking()
{
    while(UART_1_GetRxBufferSize() == 0) 
    {
        // wait until a real byte arrives
    }
    return UART_1_GetChar();
}

int ThetaOne(float Angle) // a function to take an angle value and turn it into a tuned compare value
{
    int Compare;
    // adgust comp by units of 100 until perfict 
    int min_comp = 1450; // starting point for minimum compare value to achieve zero degrees
    int max_comp = 7100; // starting point for maximum compare value to achieve 180 degrees
    
    int min_angle = 0; // minimum servo angle in relation to min_comp value
    int max_angle = 180; // maximum servo angle in relation to max_comp value
    
    Compare = ((max_comp-min_comp)/(max_angle-min_angle)) * (Angle-min_angle) + min_comp; // linear comp/angle transformation equation
    return Compare;
}

int ThetaTwo(float Angle) // a function to take an angle value and turn it into a tuned compare value
{
    int Compare;
    // adgust comp by units of 100 until perfict 
    int min_comp = 1450; // starting point for minimum compare value to achieve zero degrees
    int max_comp = 7100; // starting point for maximum compare value to achieve 180 degrees
    
    int min_angle = -90; // minimum servo angle in relation to min_comp value
    int max_angle = 90; // maximum servo angle in relation to max_comp value
    
    Compare = ((max_comp-min_comp)/(max_angle-min_angle)) * (Angle-min_angle) + min_comp; // linear comp/angle transformation equation
    return Compare;
}

int main(void)
{   
    CyGlobalIntEnable; /* Enable global interrupts. */
    PWM_1_Start();
    zer_Write (1);
    
    // Reset Servo 1 and 2 at zero degrees
    PWM_1_WriteCompare1(ThetaOne(0));
    PWM_1_WriteCompare2(ThetaTwo(0));
    CyDelay(3000);
    
    LCD_Char_1_Start();
    UART_1_Start();

    uint8 Receive;
    int ReceiveD1x, ReceiveD2x, ReceiveD1y, ReceiveD2y;

    LCD_Char_1_ClearDisplay();
    LCD_Char_1_Position(0,0);
    LCD_Char_1_PrintString("Place Object");

    // Wait for second handshake
    Receive = ReadByteBlocking();
    LCD_Char_1_ClearDisplay();
    LCD_Char_1_Position(0,0);
    LCD_Char_1_PrintNumber(Receive);

    CyDelay(2000);

    // ---------------------------
    // RECEIVE X DATA
    // ---------------------------

    LCD_Char_1_ClearDisplay();
    LCD_Char_1_Position(0,0);
    LCD_Char_1_PrintString("Decimal 1 x");
    ReceiveD1x = ReadByteBlocking();
    LCD_Char_1_Position(1,0);
    LCD_Char_1_PrintNumber(ReceiveD1x);
    CyDelay(1000);

    LCD_Char_1_ClearDisplay();
    LCD_Char_1_Position(0,0);
    LCD_Char_1_PrintString("Decimal 2 x");
    ReceiveD2x = ReadByteBlocking();
    LCD_Char_1_Position(1,0);
    LCD_Char_1_PrintNumber(ReceiveD2x);
    CyDelay(1000);

    // ---------------------------
    // RECEIVE Y DATA
    // ---------------------------

    LCD_Char_1_ClearDisplay();
    LCD_Char_1_Position(0,0);
    LCD_Char_1_PrintString("Decimal 1 y");
    ReceiveD1y = ReadByteBlocking();
    LCD_Char_1_Position(1,0);
    LCD_Char_1_PrintNumber(ReceiveD1y);
    CyDelay(1000);

    LCD_Char_1_ClearDisplay();
    LCD_Char_1_Position(0,0);
    LCD_Char_1_PrintString("Decimal 2 y");
    ReceiveD2y = ReadByteBlocking();
    LCD_Char_1_Position(1,0);
    LCD_Char_1_PrintNumber(ReceiveD2y);
    CyDelay(1000);

    // ---------------------------
    // BUILD COORDS
    // ---------------------------

    float Received_x = ReceiveD1x + (ReceiveD2x / 100.0);
    float Received_y = ReceiveD1y + (ReceiveD2y / 100.0);

    float X_Cords = Received_x - 46;
    float Y_Cords = Received_y - 46;

    char8 strx[8], stry[8];
    sprintf(strx, "%.3f", X_Cords);
    sprintf(stry, "%.3f", Y_Cords);

    LCD_Char_1_ClearDisplay();
    LCD_Char_1_Position(0,0);
    LCD_Char_1_PrintString("Value X: ");
    LCD_Char_1_PrintString(strx);

    LCD_Char_1_Position(1,0);
    LCD_Char_1_PrintString("Value Y: ");
    LCD_Char_1_PrintString(stry);

    CyGlobalIntEnable; /* Enable global interrupts. */
    PWM_1_Start();
    
///////////////////////////////////////////////////////////////////////////////////////////
//MOVE ROBOT//
    
    // Imput Var
    float X_end = X_Cords; // end point in X
    float Y_end = Y_Cords; // end point in Y
    
    // Fixed Var this is the link lengths
    float a2 = 7.0;
    float a4 = 6.4;
    
    // Var to solve for
    float Theta1 = 0.0;
    float Theta2 = 0.0;
    float r1 = 0.0;
    float phi1 = 0.0;
    float phi2 = 0.0; 
    float phi3 = 0.0;
    
    // Formulas for Joint var
    r1 = sqrt(pow(X_end,2)+(pow(Y_end,2))); //eq2
    phi1 = atan2(Y_end, X_end); //eq1 phi 1 in rad
    phi2 = acos(((a4*a4)-(a2*a2)-(r1*r1))/(-2*a2*r1)); // eq3 phi 2 in rad
    Theta1 = phi1-phi2; // eq4 in rad
    Theta1 = (Theta1/3.14159)*180; //theta 1 in deg
    phi3 = acos(((r1*r1)-(a2*a2)-(a4*a4))/(-2*a2*a4)); // eq5 phi 3 in rad
    phi3 = (phi3/3.14159)*180; //phi 3 in deg
    Theta2 = 180 - phi3; // theta 2 in deg
    
    float jump = 1.0;
    int time = 10;
    
    
    // move servo 1 to item
        float stepSize = jump;      // Angle step size in degrees
        float currentAngle = 0.0;  // 
        float targetAngle = Theta1; // 

        while(currentAngle < targetAngle)
        {
            currentAngle += stepSize;  

            // Prevent overshoot
            if(currentAngle > targetAngle)
            {
                currentAngle = targetAngle;
            }

            // Move Servo 1 to current angle
            PWM_1_WriteCompare1(ThetaOne(currentAngle));

            // Small delay controls speed/smoothness
            CyDelay(time); // 10ms delay = smoother motion
        }
        
    CyDelay(2000);
    
    
    // move servo 2 to item    
        float stepSize_2 = jump;      // Angle step size in degrees
        float currentAngle_2 = 0.0;  // 
        float targetAngle_2 = Theta2; // 

        if (Theta2 > 0) 
        {
            while(currentAngle_2 < targetAngle_2)
            {
                currentAngle_2 += stepSize_2;  

             // Prevent overshoot
                if(currentAngle_2 > targetAngle_2)
                {
                    currentAngle_2 = targetAngle_2;
                }

                // Move Servo 2 to item
                PWM_1_WriteCompare2(ThetaTwo(currentAngle_2));

                // Small delay controls speed/smoothness
                CyDelay(time); // 10ms delay = smoother motion
            }
        }
        
        // deels with neg on servo 2
        if (Theta2 < 0) 
        {
            while(currentAngle_2 > targetAngle_2)
            {
                currentAngle_2 -= stepSize_2;  

             // Prevent overshoot
                if(currentAngle_2 < targetAngle_2)
                {
                    currentAngle_2 = targetAngle_2;
                }

                // Move Servo 2 to item
                PWM_1_WriteCompare2(ThetaTwo(currentAngle_2));

                // Small delay controls speed/smoothness
                CyDelay(time); // 10ms delay = smoother motion
            }
        }
        
    
    
    /*
    //cheet move servo 2 item
    PWM_1_WriteCompare2(ThetaTwo(Theta2));
    */
    CyDelay(5000);
    
    // TURN ON MAGNET
    // Move down
    
    Down_Write (1);
    CyDelay(1100);
    Down_Write (0);
    
     zer_Write (0);
     CyDelay(2000); 
    
    // Move up
     Up_Write (1);
     CyDelay(1500);
     Up_Write (0);
    
     CyDelay(5000);
    
    
    
    // move servo 2 to 0 
        
        float stepSize_4 = jump;      // Angle step size in degrees
        float currentAngle_4 = Theta2;  // 
        float targetAngle_4 = 0; // 

        // deels with neg on servo 2
        if (0 > Theta2) 
        {
            while(currentAngle_4 < targetAngle_4)
            {
                currentAngle_4 += stepSize_4;  

             // Prevent overshoot
                if(currentAngle_4 > targetAngle_4)
                {
                    currentAngle_4 = targetAngle_4;
                }

                // Move Servo 2 to item
                PWM_1_WriteCompare2(ThetaTwo(currentAngle_4));

                // Small delay controls speed/smoothness
                CyDelay(time); // 10ms delay = smoother motion
            }
        }
        
        
        if (0 < Theta2) 
        {
            while(currentAngle_4 > targetAngle_4)
            {
                currentAngle_4 -= stepSize_4;  

             // Prevent overshoot
                if(currentAngle_4 < targetAngle_4)
                {
                    currentAngle_4 = targetAngle_4;
                }

                // Move Servo 2 to item
                PWM_1_WriteCompare2(ThetaTwo(currentAngle_4));

                // Small delay controls speed/smoothness
                CyDelay(time); // 10ms delay = smoother motion
            }
        }
    
    
    /*
    //cheet move servo 2 item
    PWM_1_WriteCompare2(ThetaTwo(0));
    */
     CyDelay(5000);
    
    // move servo 1 drop zone
    
        float stepSize_3 = jump;      // Angle step size in degrees
        float currentAngle_3 = Theta1;  // 
        float targetAngle_3 = 180; // 

        while(currentAngle_3 < targetAngle_3)
        {
            currentAngle_3 += stepSize_3;  

            // Prevent overshoot
            if(currentAngle_3 > targetAngle_3)
            {
                currentAngle_3 = targetAngle_3;
            }

            // Move Servo 1 to current angle
            PWM_1_WriteCompare1(ThetaOne(currentAngle_3));

            // Small delay controls speed/smoothness
            CyDelay(time); // 10ms delay = smoother motion
        }
    
    
           
     CyDelay(5000);
    
    // Move down
    Down_Write (1);
    CyDelay(1000);
    Down_Write (0);
    
    // turn off magnet
     zer_Write (1); // Turn LED off
    
    CyDelay(2000); 
    
    // Move up
    Up_Write (1);
    CyDelay(1500);
    Up_Write (0);
    
    CyDelay(5000);
    
    // move servo 1 to defalt
        float stepSize_5 = jump;      // Angle step size in degrees
        float currentAngle_5 = 180.0;  // 
        float targetAngle_5 = 0; // 

        while(currentAngle_5 > targetAngle_5)
        {
            currentAngle_5 -= stepSize_5;  

            // Prevent overshoot
            if(currentAngle_5 < targetAngle_5)
            {
                currentAngle_5 = targetAngle_5;
            }

            // Move Servo 1 to current angle
            PWM_1_WriteCompare1(ThetaOne(currentAngle_5));

            // Small delay controls speed/smoothness
            CyDelay(time); // 10ms delay = smoother motion
        }
        
    
    
    /* Reset Servo 1 and 2 at zero degrees
    PWM_1_WriteCompare1(ThetaOne(0));
    PWM_1_WriteCompare2(ThetaTwo(0));
    */
    CyDelay(3000);
    
    LCD_Char_1_ClearDisplay();
    LCD_Char_1_Position(0,0);
    LCD_Char_1_PrintString("Job Done Push");
    LCD_Char_1_Position(1,0);
    LCD_Char_1_PrintString("R For Next Job");
}

/* [] END OF FILE */
