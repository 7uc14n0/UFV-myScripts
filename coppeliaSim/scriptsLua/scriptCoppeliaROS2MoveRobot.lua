function poseCallback(msg)
    sim.addStatusbarMessage(string.format(
        'Pose received: x=%.2f y=%.2f z=%.2f',
        msg.position.x, msg.position.y, msg.position.z
    ))
end

function cmdVelCallback(msg)
    targetLinearVelocity = msg.linear.x
    targetAngularVelocity = msg.angular.z
end

function sysCall_init()
    sim = require('sim')            -- funções da API do CoppeliaSim
    simROS2 = require('simROS2')    -- plugin ROS2

    -- Handle do próprio robô
    objectHandle = sim.getObject('.')
    objectAlias = sim.getObjectAlias(objectHandle, 3)

    -- Handles dos motores do Pioneer
    leftMotor = sim.getObjectHandle('Pioneer_p3dx_leftMotor')
    rightMotor = sim.getObjectHandle('Pioneer_p3dx_rightMotor')

    -- Inicializa velocidades
    targetLinearVelocity = 0.0
    targetAngularVelocity = 0.0

    -- Publisher para publicar comandos próprios (opcional/teste)
    publisher = simROS2.createPublisher('/pioneer/cmd_vel', 'geometry_msgs/msg/Twist')

    -- Subscriber para pose
    subscriber_pose = simROS2.createSubscription('/pioneer/pose', 'geometry_msgs/msg/Pose', 'poseCallback')

    -- Subscriber para comandos de velocidade
    subscriber_cmd = simROS2.createSubscription('/pioneer/cmd_vel', 'geometry_msgs/msg/Twist', 'cmdVelCallback')
end

function sysCall_actuation()
    -- Publica um comando (opcional, para teste em loop interno)
    local twist = {
        linear = { x = 0.1, y = 0.0, z = 0.0 },
        angular = { x = 0.0, y = 0.0, z = 0.2 }
    }
    -- simROS2.publish(publisher, twist)

    -- Cinemática diferencial do Pioneer
    local wheelRadius = 0.0975
    local interWheelDistance = 0.331

    local leftVel = (targetLinearVelocity - targetAngularVelocity * interWheelDistance / 2) / wheelRadius
    local rightVel = (targetLinearVelocity + targetAngularVelocity * interWheelDistance / 2) / wheelRadius

    sim.setJointTargetVelocity(leftMotor, leftVel)
    sim.setJointTargetVelocity(rightMotor, rightVel)
end

function sysCall_cleanup()
    simROS2.shutdownPublisher(publisher)
    simROS2.shutdownSubscription(subscriber_pose)
    simROS2.shutdownSubscription(subscriber_cmd)
end
