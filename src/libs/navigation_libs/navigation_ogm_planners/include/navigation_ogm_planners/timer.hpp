#pragma once

#include <chrono>
#include <iostream>
#include <string>

/**
 * @brief Simple timer class to measure execution time of code blocks.
 *
 * Uses `std::chrono::system_clock` to measure elapsed time between
 * `Begin()` and `End()`. Can output the time to console or return it.
 */
class Timer
{
   public:
    /**
     * @brief Constructor. Automatically starts the timer.
     */
    Timer()
    {
        Begin();
    }

    /**
     * @brief Starts or restarts the timer.
     */
    void Begin()
    {
        start_ = std::chrono::system_clock::now();
    }

    /**
     * @brief Ends the timer and prints the elapsed time in milliseconds.
     *
     * @param task_name Name of the task to print alongside elapsed time.
     */
    void End(const std::string& task_name)
    {
        end_ = std::chrono::system_clock::now();
        std::chrono::duration<double> use_time = end_ - start_;

        std::cout.precision(3);
        std::cout << task_name << " use time(ms): " << use_time.count() * 1000 << std::endl;
    }

    /**
     * @brief Ends the timer and returns the elapsed time in milliseconds.
     *
     * @return double Elapsed time in milliseconds.
     */
    double End()
    {
        end_ = std::chrono::system_clock::now();
        std::chrono::duration<double> use_time = end_ - start_;
        return use_time.count() * 1000.0;
    }

   private:
    std::chrono::time_point<std::chrono::system_clock> start_; /**< Start time point */
    std::chrono::time_point<std::chrono::system_clock> end_;   /**< End time point */
};
