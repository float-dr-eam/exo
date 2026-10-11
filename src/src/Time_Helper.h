#ifndef TIME_HELPER_H
#define TIME_HELPER_H

//Safety cap. Contexts are allocated lazily (see _Controller::_t_context/_sim_context), so the real
//usage is Exo::run (2) + the selected controller of each joint + ComsMCU/ExoBLE (< 30 total).
//Exceeding this makes generate_new_context() return 0, and tick(0) returns 0 forever, which would
//silently freeze Exo::run()'s timed block. It logs LogLevel::Error when it happens.
#define MAX_TICKERS 64

#include <stdint.h>
#include <vector>

/* Class to help track the time of code execution. The class uses a singleton design pattern. 
 * 
 Example usage: 
 *      Time_Helper* my_time_helper_singleton = get_instance();
 *      static const float my_context = my_time_helper_singleton->generate_new_context();
 *      static my_delta_time;
 *      my_delta_time = my_time_helper_singleton->tick(my_context);
 *
 * The above code gets a reference to the singleton and uses it to generate a persisent context (see below). 
 * 'my_delta_time' will be filled with the time between the calls to tick in microseconds (first call will return 0).
 * 
 * When you are done with a context, clean it up using 'destroy_context'. The singleton defaults to microseconds;
 * construct Time_Helper(false) directly if you need milliseconds. 
 * 
 * If 'tick()' is continuosly returning 0, you are passing an invalid context. 
 *
 */

typedef struct {
    float context;
    uint32_t old_time = 0;
    bool has_tick = false;
    int k_index;
} ticker_t;

class Time_Helper
{
    public:
        Time_Helper(bool use_micros=true);
        static Time_Helper* get_instance();

        float peek(float context);
        float tick(float context);

        float generate_new_context();
        void destroy_context(float context);
    
    private:
        bool _context_conflicts(float context);
        ticker_t* _ticker_from_context(float context);

        int ticker_count = 0;
        std::vector<ticker_t> tickers;

        bool _k_use_micros;
};

#endif