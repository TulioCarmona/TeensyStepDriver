/*
* Implementation of the StepMotor class.
*
* Two-timer pulse architecture
* ----------------------------
* 	_stepTimer(Periodic Timer)
*		Fires every 1/speed µs
*		Runs trapezoidal profile math
*		Pulls STEP pin HIGH
*		Arms _pulseTimer for PULSE_WIDTH_US later, then returns inmediately
*
*	_pulseTimer(OneShotTimer)
*		Fires exactly PULSE_WIDTH_US after the rising edge
*		Pulls STEP pin LOW
*
* Speed range
* -----------
*	Low end: MIN_SPEED_SPS = 1 steps/s  -> period = 1'000'000 µs
*	High end: MIN_PERIOD_US = 14 µs  -> speed = 71'400 steps/s
*/
#include "TeensyStepDriver.h"

/*StepMotor::StepMotor(uint8_t stepPin, uint8_t dirPin, TimerType stepTimerType,
					 TimerType pulseTimerType, bool invertDir)
	: _stepPin(stepPin),
	  _dirPin(dirPin),
	  _invertDir(invertDir),
	  _stepTimer(stepTimerType),
	  _pulseTimer(pulseTimerType)
{}*/

StepMotor::StepMotor(uint8_t stepPin, uint8_t dirPin, TimerGenerator periodicTmr, TimerGenerator oneshotTmr, bool invertDir)
	: _stepPin(stepPin),
	  _dirPin(dirPin),
	  _invertDir(invertDir),
	  _stepTimer(periodicTmr),
	  _pulseTimer(oneshotTmr)
{}

//----Helper
static inline uint32_t speed2Period_us(float absSpd){
	if (absSpd < MIN_SPEED_SPS) absSpd = MIN_SPEED_SPS;
	uint32_t period = (uint32_t)(1'000'000.0f/absSpd);
	if(period < MIN_PERIOD_US) period = MIN_PERIOD_US; // Enforce hardware ceiling
	if(period > 1'000'000u) period = 1'000'000u; // Cap at 1 step/s
	return period;
}

//----Public API

void StepMotor::begin(){
	pinMode(_stepPin, OUTPUT);
	pinMode(_dirPin, OUTPUT);
	digitalWriteFast(_stepPin, LOW);
	digitalWriteFast(_dirPin, _invertDir ? HIGH : LOW);

	// Periodic step timer - long placeholder period; stoppped until a movement starts
	_stepTimer.begin([this]() {_stepISR(this); }, 1'000'000 /*us*/);
	_stepTimer.stop();
	// One-shot pulse timer — fires on demand to end each STEP pulse
	_pulseTimer.begin([this]() {_pulseISR(this); });

	_running = false;
	_stopRequest = false;
	_continuous = false;
	_targetSpeed = 0.0f;
	_currentSpeed = 0.0f;
	_currentPos = 0;
	_targetPos = 0;
}

void StepMotor::setMaxSpeed(float stepsPerSec){
	if (stepsPerSec > 0.0) _maxSpeed = stepsPerSec;
}

void StepMotor::setAccel(float accel){
	if (accel > 0.0) _accel = accel;
}

void StepMotor::moveTo(int32_t absPos) {
    bool restart = false;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        const bool hasDistance = (absPos != _currentPos);
        const bool forward = (absPos > _currentPos);

        _continuous = false;
        _targetPos = absPos;
        _stopRequest = false;

        restart = hasDistance && _prepareRestart(forward);
    }

    if (restart) {
        _startMove();
    }
}

void StepMotor::moveRelative(int32_t detalSteps){
	moveTo(_currentPos + detalSteps);
}

void StepMotor::runSpeed(float spd){
	if (spd == 0.0f) {stop(); return; }

	// Clamp magnitude to valid range
	const float sign = (spd > 0.0f) ? 1.0f : -1.0f;
	float magnitude = fabsf(spd);
	if (magnitude < MIN_SPEED_SPS) magnitude = MIN_SPEED_SPS;
	if (magnitude > _maxSpeed) magnitude = _maxSpeed;
	const bool forward = (sign > 0);
	const uint8_t dirLevel = (forward ^ _invertDir) ? LOW : HIGH;

	const bool sameDirection = (forward == (_targetSpeed > 0.0f));

	if (_running && _continuous && !_stopRequest && sameDirection) {
	    _targetSpeed = sign * magnitude;
	    return;
	}

	// Waits for last step pulse to finish before changind the state of the DIR pin 
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (digitalReadFast(_dirPin) != dirLevel) {
            _finishStepPulse();
            digitalWriteFast(_dirPin, dirLevel);
            delayMicroseconds(1);
    	}
    }

	_targetSpeed = sign*magnitude; // Store the target cruise speed so the ISR can read it.
	_continuous = true;
	_stopRequest = false;

	if(!_running){ 
		// Cold-start: seed from minimum speed in the requested direction
		_currentSpeed = sign*MIN_SPEED_SPS;
		_running = true;
		//digitalWriteFast(_dirPin, (sign > 0.0f) ? LOW : HIGH);
		_stepTimer.setPeriod(speed2Period_us(fabsf(_currentSpeed)));
		_stepTimer.start();
	}
	// If already running the ISR picks up _continuous and _targetSpeed on its very next tick.
}

void StepMotor::stop(){
	_stopRequest = true; // ISR starts decel ramp on next tick
}

void StepMotor::forceStop(){
	_stepTimer.stop();
	_running = false;
	_stopRequest = false;
	_continuous = false;
	_currentSpeed = 0.0f;
	digitalWriteFast(_stepPin, LOW);
}

void StepMotor::smoothStop(bool smooth){
	_smoothStp = smooth;
}

bool StepMotor::isRunning() const {return _running; }
int32_t StepMotor::currentPosition() const {return _currentPos; }
int32_t StepMotor::targetPosition() const {return _targetPos; }

void StepMotor::setCurrentPosition(int32_t position){
	if (_running) forceStop();
	_currentPos = position;
	_targetPos = position;
}

//----Internal helpers

void StepMotor::_startMove(){
	const int32_t delta = _targetPos - _currentPos;
	if (delta == 0) return;

	// Set direction pin with setup-time margin	
	const bool forward = (delta > 0);
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
	    _finishStepPulse();
	    digitalWriteFast(_dirPin, (forward ^ _invertDir) ? LOW : HIGH); // XOR operation
	    delayMicroseconds(1); // DIR setup: most drivers need >= 200 ns
	}

	/*float minDistance = fabsf(_maxSpeed*_maxSpeed/_accel); // Min distance required to run a trapezoidal speed profile
	int32_t absDelta = abs(delta);
	if (absDelta < ((int)minDistance + 1)) {
		Serial.println("Distance to short.");
		Serial.printf("Min distance = %.4f, Delta = %d\n", minDistance, absDelta);
	}*/

	if (!_running) {
    const float cruiseSpeed = _maxSpeed;
    const float startSpeed = fminf(cruiseSpeed, fmaxf(MIN_SPEED_SPS, sqrtf(0.5f * _accel)));

    _currentSpeed = forward ? startSpeed : -startSpeed;
    _stepTimer.setPeriod(speed2Period_us(startSpeed));
    _running = true;
    _stepTimer.start();
	}
	// If already running: _targetPos was updated above; the ISR re-evaluates on its very next tick automatically.
}

bool StepMotor::_prepareRestart(bool forward) {
    if (!_running) return true;

    const bool movingForward = (_currentSpeed > 0.0f);
    if (forward == movingForward) return false;

    // Abrupt stop: prevent further steps before changing DIR.
    _stepTimer.stop();
    _running = false;
    _currentSpeed = 0.0f;

    // Preserve the last pulse instead of cutting it short. Interrupts are disabled, so finishes the pulse here.
    if (digitalReadFast(_stepPin) == HIGH) {
        delayMicroseconds(PULSE_WIDTH_US);
    }

    _pulseTimer.stop();
    digitalWriteFast(_stepPin, LOW);

    return true;
}

void StepMotor::_finishStepPulse() {
    if (digitalReadFast(_stepPin) == HIGH) {
        delayMicroseconds(PULSE_WIDTH_US);
    }

    _pulseTimer.stop();
    digitalWriteFast(_stepPin, LOW);
}

//----ISR

// static
void StepMotor::_pulseISR(StepMotor* self){
	digitalWriteFast(self->_stepPin, LOW); // End of step pulse
}

// static
void StepMotor::_stepISR(StepMotor* self) {
    if (!self->_running) return;
    // Snapshot of curretn state
    const bool continuous = self->_continuous;
    const bool stopRequested = self->_stopRequest;
    const bool smooth = self->_smoothStp;
    const int32_t position = self->_currentPos;
    const int32_t remaining = continuous ? 0 : self->_targetPos - position;
    const float speed = self->_currentSpeed;

    float magnitude = fmaxf(fabsf(speed), MIN_SPEED_SPS);

    const bool targetReached = !continuous && remaining == 0;
    const bool stopNow = stopRequested && (!smooth || magnitude <= MIN_SPEED_SPS);

    // Stops motor if requested or target reached
    if (targetReached || stopNow) {
        self->_running = false;
        self->_stepTimer.stop();
        self->_currentSpeed = 0.0f;
        self->_stopRequest = false;
        self->_continuous = false;
        return;
    }

    bool forward;

    if (stopRequested) { // deceleration ramp
        // Keep the active direction while braking.
        forward = continuous ? self->_targetSpeed >= 0.0f : speed > 0.0f;
        magnitude = fmaxf(MIN_SPEED_SPS, magnitude - self->_accel / magnitude);
    }
    else {
        float cruiseSpeed;

        if (continuous) {
            const float targetSpeed = self->_targetSpeed;
            forward = targetSpeed >= 0.0f;
            cruiseSpeed = fabsf(targetSpeed);
        }
        else {
            forward = remaining > 0;
            cruiseSpeed = self->_maxSpeed;
        }

        bool braking = false;

        if (!continuous && smooth) {
            braking = fabsf(static_cast<float>(remaining)) <= (magnitude * magnitude) / (2.0f * self->_accel);
        }

        if (braking) {
            magnitude = fmaxf(MIN_SPEED_SPS, magnitude - self->_accel / magnitude);
        }
        else if (magnitude < cruiseSpeed) { // Acceleration ramp
            magnitude = fminf(cruiseSpeed, magnitude + self->_accel / magnitude);
        }
        else { // cruise mode
            magnitude = cruiseSpeed;
        }
    }

    // Emit step pulse (non-blocking)
    // Updates steps count
    self->_currentSpeed = forward ? magnitude : -magnitude;
    self->_currentPos = position + (forward ? 1 : -1);

    digitalWriteFast(self->_stepPin, HIGH);
    self->_pulseTimer.trigger(PULSE_WIDTH_US); // Schedule the falling edge PULSE_WIDTH_US from now — no blocking wait.
    self->_stepTimer.setPeriod(speed2Period_us(magnitude)); // Reschedule step timer
}
