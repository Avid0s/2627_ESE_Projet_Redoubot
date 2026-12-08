

void mapping_init(int width, int length){
    //say the tabale is 3 meters by 4 meters, an we want a pixel of the resolution to be around a quatrer of a can, so around 2 cm squares
    //3x4 width and height 2cm = 150 by 200 should be good
    global bool point_Map[width][length];
}

void generate_map(void){
    //clear map

    //get bot coords on map

    //command to make the bot spin
    //command to get the tof value, and accelerometer value every 5 ms

    ////calculate coords of detection from tof and accelero
    ////tof val = hypotenuse
    ////angle robot = angle 1
    //// 180 - angle robot - 90 = angle 2
    //// tan(l1/l2) = a1/a2 <=> l1/l2 = atan(a1/a2)
    //// cos(angle rob) * tof = l1
    //// l2 = 1/(atan(a1/a2)/l1)
    //// 
    //// 
    //filter out the walls
    
}

void update_map(void){
    //same as above but w/o clearing map?
    //need to clear removed cans too
}