#include "core/App.hpp"
#include <SDL3/SDL_main.h>
#include <iostream>

int SDL_main(int argc, char *argv[])
{
    std::cerr << "Starting SDL application..." << std::endl;

    App app("Kinematic Chain Path", 1200, 720);

    if (!app.init())
    {
        std::cerr << "Failed to initialize application" << std::endl;
        return 1;
    }

    app.run();
    return 0;
}
