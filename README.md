# qu3e

qu3e is a compact, light-weight and fast 3D physics engine in C++. 
It has been specifically created to be used in games. It is portable with no 
external dependencies other than the C++ standard library. 
qu3e is designed to have an extremely simple interface for creating and manipulating rigid bodies.

qu3e is of particular interest to those in need of a fast and simple 3D physics engine, 
without spending too much time learning about how the whole engine works. 
In order to keep things very simple and friendly for new users, **only box collision** is supported. 
No other shapes are supported (capsules and spheres may be added in the future if requested).

![screenshot 2](/screenshots/drop.gif?raw=true)

## Using qu3e
Using qu3e is about creating rigid bodies and attaching boxes to them. 
When a rigid body is initially created it exists without any collision information. 
Any number of shapes can be attached to a rigid body. 
All shapes are defined relative to their owning rigid body, or in other words: 
all shapes are defined in model space, where model space is the reference frame of the 
parent rigid body.

The only header that should need to be included is **q3.h**. 
First create a physics scene. Usually only one physics scene needs to ever be created. 
The user must specify a fixed timestep upon scene creation:

```c++
#include "q3.h"

q3Scene scene( 1.0 / 60.0 );
```

A rigid body is created from a physics scene, and rigid bodies (or shapes) cannot be shared between different scenes. Rigid bodies are created by first creating a **q3BodyDef** object. Def objects can be created right on the stack:

```c++
q3BodyDef bodyDef;
q3Body* body = scene.CreateBody( bodyDef );
```

The **q3BodyDef** can be passed to a scene in return for a new rigid body. 
The body definition lets the user specify many settings. See q3Body.h for details. 
Once a rigid body is constructed any number of boxes can be added to it by providing 
the body with a **q3BoxDef**:

```c++
q3BoxDef boxDef; // See q3Box.h for settings details
q3Transform localSpace; // Contains position and orientation, see q3Transform.h for details
q3Identity( localSpace ); // Specify the origin, and identity orientation

// Create a box at the origin with width, height, depth = (1.0, 1.0, 1.0)
// and add it to a rigid body. The transform is defined relative to the owning body
boxDef.Set( localSpace, q3Vec3( 1.0, 1.0, 1.0 ) );
body->AddBox( boxDef );
```

To simulate the scene simply call **scene.Step( )**. 
This will simulate the world forward in time by the timestep specified at the 
scene's construction (usually 1/60 or 1/30).

## License
> Originally developed by [Randy Gaul](http://randygaul.net), 
see [qu3e](https://github.com/RandyGaul/qu3e/).  
> 
> *Erin Catto*'s online resources, such as [Box2D](http://box2d.org) provided a major 
inspiration to most of the code within **qu3e**. Special thank you to *Dirk Gregorius*
and *Nathan Carlson* for the frequent and invaluable help and advice.

qu3e is licensed under the [zlib license](http://en.wikipedia.org/wiki/Zlib_License), see [LICENSE](LICENSE) for more information.
