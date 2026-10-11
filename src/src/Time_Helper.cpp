#include "Time_Helper.h"
#include "Logger.h"
#include <Arduino.h>

/* Public */
Time_Helper::Time_Helper(bool use_micros)
{
    _k_use_micros = use_micros;
}

Time_Helper* Time_Helper::get_instance()
{
    static Time_Helper* instance = new Time_Helper;
    return instance;
}

float Time_Helper::peek(float context)
{
    uint32_t new_time = ((_k_use_micros) ? (micros()):(millis()));
    
    ticker_t* ticker = _ticker_from_context(context);
    
    //The context does not exist or this is the tickers first tick
    if (ticker->k_index < 0 || !ticker->has_tick) {
        return 0;
    }
    
    return static_cast<float>(new_time - ticker->old_time);
}

float Time_Helper::tick(float context)
{
    uint32_t new_time;
    if (_k_use_micros) 
    {
        new_time = micros();
    }
    else
    {
        new_time = millis();
    }
    
    ticker_t* ticker = _ticker_from_context(context);
    
    //The context does not exist
    if (ticker->k_index < 0) {
        return 0;
    }

    //First tick: start the clock, return 0
    if (!ticker->has_tick) {
        ticker->old_time = new_time;
        ticker->has_tick = true;
        return 0;
    }

    uint32_t return_time = new_time - ticker->old_time;
    ticker->old_time = new_time;
    return static_cast<float>(return_time);
}

float Time_Helper::generate_new_context()
{
    if (ticker_count >= (MAX_TICKERS )) {
        logger::println("Time_Helper::generate_new_context->MAX_TICKERS exhausted, returning invalid context 0", LogLevel::Error);
        return 0;
    }
    bool searching = true;
    float found;
    while (searching) {
        float new_context = random(1, 1000);
        if (!_context_conflicts(new_context)) {
            found = new_context;
            searching = false;
        }
    }

    //Track new ticker instance
    ticker_t new_ticker;
    new_ticker.context = found;
    new_ticker.old_time = 0;
    new_ticker.has_tick = false;
    new_ticker.k_index = ticker_count;

    tickers.push_back(new_ticker);
    ticker_count++;

    return found;
}

void Time_Helper::destroy_context(float context)
{
    ticker_t* ticker_to_destroy = _ticker_from_context(context);
    if (ticker_to_destroy->k_index < 0) {
        return;
    }
    int index = ticker_to_destroy->k_index;
    tickers.erase(tickers.begin()+index);
    for (int i = index; i < (int)tickers.size(); i++) {
        tickers[i].k_index = i;
    }
    ticker_count--;
}

/* Private */
bool Time_Helper::_context_conflicts(float context)
{
    for (int i=0; i < tickers.size(); i++) {
        if (context == tickers[i].context) {
            return true;
        }
    }
    return false;
}

ticker_t* Time_Helper::_ticker_from_context(float context)
{
    static ticker_t err_ticker = {
        .context = 0,
        .old_time = 0,
        .has_tick = false,
        .k_index = -1
    };
    for (int i=0; i < tickers.size(); i++) {
        if (context == tickers[i].context) {
            return &tickers[i];
        }
    }
    return &err_ticker;
}