

void mapping_init(int width, int length){
    //say the tabale is 2 meters by 3 meters, an we want a pixel of the resolution to be around 1 cm squares
    //200 by 300 should be good
    global bool point_Map[width][length];
}

void clear_map(void){
    for (int i = 0; i < width; i++){
        for (int j = 0; j < length; j++){
            point_Map[i][j] = false;
        }
    }
}

void generate_map(void){
    //get bot coords on map from odom

    //command to make the bot spin
    //command to get the tof value, and accelerometer value every 5 ms

    if (tof < 100){
        ////calculate coords of bot from accelero
        ////calculate coord of detection from tof and angle of bot
        y_detection = cos(angle_robot) * tof;
        angle_oppos = 180 - angle_robot - 90;
        x_detection = 1/(atan(angle_robot/angle_oppos)/y_detection);

        int x_rounded = roundf(x_detection);
        int y_rounded = roundf(y_detection);

        point_Map[x_rounded][y_rounded] = true;
        ////tof val = hypotenuse
        ////angle robot = angle 1
        ////180 - angle robot - 90 = angle 2
        ////tan(l1/l2) = a1/a2 <=> l1/l2 = atan(a1/a2)
        ////cos(angle rob) * tof = l1
        ////l2 = 1/(atan(a1/a2)/l1) 
    }


    //// 
    //filter out the walls
    //check if a detection has neighbors, and if those neighbors have neighbors, if so, then it is a wall and should be removed from the map
    
}

void print_map(void){
    for (int i = 0; i < width; i++){
        for (int j = 0; j < length; j++){
            if (point_Map[i][j] == true){
                printf("1");
            } else {
                printf("0");
            }
        }
        printf("\n");
    }
}

void update_map(void){
    //same as above but w/o clearing map?
    //need to clear removed cans too
}