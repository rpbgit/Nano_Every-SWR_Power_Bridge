// 22-Dec-2026 zv			helpful tool to stall execution and await a keyboard input to continue. 

#pragma once  	// compiler directive to only include this header file once.  #pragma once is a non-standard
				//  (though widely supported) C/C++ preprocessor directive that tells the compiler to 
				//	include a header file only once during a single compilation unit. 
				
// a widget to stop/hold further execution of the code until we get sent something from the host
// it will also print out the line of source code it is being executed in.  DO NOT USE _stall()...
//  use the stall() macro definition below. 
void _stall(){
  while(Serial.read() != -1){;}
  while(!Serial.available()){;}   // spin here waiting for something from the pc to be sent.
  delay(100);
  while(Serial.read() != -1){;}  // gobble up any chars in the input buffer, then go on
}

// USE THIS ! 
// place stall() into your code to temporarily stop execution until keyboard input... 
#define stall() Serial.print(F("Stall @ line # "));Serial.print(__LINE__);Serial.println(F(" , spacebar to continue..."));_stall();