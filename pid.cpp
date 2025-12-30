#include <SFML/Graphics.hpp> // GRAPHICS USER INTERFACE
#include <Eigen/Dense>// LINEAR ALGEBRA
#include <iostream>
#include <string>
#include <cmath>
#include <thread>
#include <chrono>
#include <vector>

using namespace std;

#define PI 3.14159265

// clang++ -std=c++17 -o pid pid.cpp \-I/usr/local/opt/eigen/include/eigen3 \-I/usr/local/include \-L/usr/local/lib \-lsfml-graphics -lsfml-window -lsfml-system 


// Global Variables
double fps = 24;

sf::Texture rocketTexture;
sf::Sprite rocketSprite(rocketTexture);
sf::Font font;


class Object {
public:
    Eigen::Vector2d position{0, 0}; // unit: meter
    Eigen::Vector2d velocity{0, 0};
    Eigen::Vector2d com{0, 0}; // center of mass
    Eigen::Vector2d ap{50, 0}; // application point
    double rotation = 0;
    double angularVelocity = 0;// angular velocity
    double mass = 1;// unit: kilograms


    void update(double force, double dt) {
        angularVelocity += dt * (force)/(mass*sqrt(pow(ap[0],2)+pow(ap[1],2)));
        rotation += angularVelocity*dt;
    }

    void draw(sf::RenderWindow* window, std::vector<int> dimension) {
        sf::Sprite rocketSprite(rocketTexture); // Make sure texture is accessible

        float rocketX = position[0] + dimension[0] / 2;
        float rocketY = -(position[1] - dimension[1] / 2);
        float angle = -(rotation)/ PI * 180 - 90;

        // Set origin to center of the sprite for proper rotation
        rocketSprite.setOrigin(
            rocketSprite.getTexture()->getSize().x / 2.0f + com[0],
            rocketSprite.getTexture()->getSize().y / 2.0f + com[1]
        );

        // Set position and rotation
        rocketSprite.setPosition(rocketX, rocketY);
        rocketSprite.setRotation(angle);
        rocketSprite.setScale(0.5f, 0.5f); // Scale down if needed

        window->draw(rocketSprite);

        sf::Vertex line1[] =
        {
            sf::Vertex(sf::Vector2f(rocketX, rocketY), sf::Color::Blue),
            sf::Vertex(sf::Vector2f(rocketX + 1000 * cos(angle/180*PI), rocketY - 1000 * sin(-angle/180*PI)), sf::Color::Blue)
        };
        window->draw(line1, 2, sf::Lines);

        sf::Vertex line2[] =
        {
            sf::Vertex(sf::Vector2f(rocketX, rocketY), sf::Color::Red),
            sf::Vertex(sf::Vector2f(rocketX, rocketY - 1000), sf::Color::Red)
        };
        window->draw(line2, 2, sf::Lines);
    }



};



int main() {

    if (!rocketTexture.loadFromFile("rocket.png")) {
        std::cerr << "Failed to load rocket.png!" << std::endl;
    }
    if (!font.loadFromFile("arial.ttf")) {
        std::cerr << "Failed to load font!" << std::endl;
    }

    vector<int> dimension{1000, 1000};
    sf::RenderWindow* window = new sf::RenderWindow(sf::VideoMode(dimension[0], dimension[1]), "PID", sf::Style::Close); // window
    Object* rocket = new Object();

    double p = 0;
    double i = 0;
    double d = 0;
    // double pg = 10;
    // double ig = 0;
    // double dg = 4;
    double pg = 5;
    double ig = 0;
    double dg = 2;
    double maxctrl = 10; // Maximum absolute value of control output.
    double ctrl = 0; // current control output
    int naccum = 5; // Number of errors to be accumilated.
    double err = 0; // error value.
    double tgt = 0; // target value
    vector<double> accumilator;

    double mouseDownRot = 0;
    sf::Vector2i mouseDownPos;
    sf::Vector2i mouseUpPos;

    bool isDragging = false;

    sf::Text rotationText;
    rotationText.setFont(font);
    rotationText.setCharacterSize(24);
    rotationText.setFillColor(sf::Color::Black);
    rotationText.setPosition(10.f, 10.f); // top-left corner

    sf::Text errorText;
    errorText.setFont(font);
    errorText.setCharacterSize(24);
    errorText.setFillColor(sf::Color::Black);
    errorText.setPosition(10.f, 50.f); // top-left corner
    
    double dt = 0;
    while ((*window).isOpen()) {
        auto sf = chrono::steady_clock::now(); // start frame

        float rotationDeg = (*rocket).rotation; // assuming rocket is a pointer to a sprite
        



        sf::Event event;
        while ((*window).pollEvent(event)) { // handle events
            if (event.type == sf::Event::Closed) {
                (*window).close();
            }

            if (event.type == sf::Event::MouseButtonPressed && event.mouseButton.button == sf::Mouse::Left) {
                mouseDownPos = sf::Mouse::getPosition(*window);
                mouseDownRot = (*rocket).rotation;
                isDragging = true;
            }

            if (event.type == sf::Event::MouseButtonReleased && event.mouseButton.button == sf::Mouse::Left) {
                isDragging = false;
            }

            if (event.type == sf::Event::MouseMoved && isDragging) {
                sf::Vector2i currentPos = sf::Mouse::getPosition(*window);
                double deltaX = currentPos.x - mouseDownPos.x;

                (*rocket).rotation = mouseDownRot + deltaX / 100;

                if ((*rocket).rotation > PI) (*rocket).rotation -= 2*PI;
                else if ((*rocket).rotation < -PI) (*rocket).rotation += 2*PI;
            }
        }
        err = tgt - (*rocket).rotation;
        if (!isDragging) {
            // Accumilator
            
            accumilator.insert(accumilator.begin(), err);
            if (accumilator.size() >= naccum) {
                accumilator.pop_back();
            }

            // P
            p = pg * err; 
            // I
            i = 0;
            for (int j = 0; j < accumilator.size(); j++) {
                i += accumilator[j]*(dt / 1000);
            }
            i = ig * i;
            // D
            if (accumilator.size() >= 2) {
                d = (accumilator[0] - accumilator[1]) / (dt / 1000) * dg;
            }

            ctrl = p + i + d;
            if (abs(ctrl) > maxctrl) { // limit output
                ctrl = ctrl / abs(ctrl) * maxctrl;
            }
            (*rocket).update(ctrl*100, dt / 1000);
        }   


        (*window).clear(sf::Color::White); // clear the page
        (*rocket).draw(window, dimension);
        rotationText.setString("Rotation: " + std::to_string((*rocket).rotation / PI * 180));
        (*window).draw(rotationText);
        errorText.setString("Error: " + std::to_string(-err));
        (*window).draw(errorText);
        (*window).display();







        auto td = chrono::duration_cast<std::chrono::milliseconds>(chrono::steady_clock::now() - sf); // time duration
        if (td.count() < (1000 / fps)) {
            this_thread::sleep_for(chrono::milliseconds(static_cast<int>(1000 / fps)) - td);
        }
        auto ef = chrono::steady_clock::now(); // end frame
        dt = chrono::duration_cast<std::chrono::milliseconds>(ef - sf).count(); // delta time
    }
}

