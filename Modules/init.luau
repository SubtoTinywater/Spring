--[[
	Spring
	A critically-damped harmonic oscillator spring, useful for smoothing
	values (camera sway, UI motion, viewmodel bob, etc).

	API:
		Spring.new(initial, damper, speed, clock) -> Spring

		spring:Impulse(velocity)   -- kick the spring with an added velocity
		spring:TimeSkip(delta)     -- fast-forward the spring by `delta` seconds

		spring.Value / spring.Position / spring.p   -- current position (get/set)
		spring.Velocity / spring.v                  -- current velocity (get/set)
		spring.Target / spring.t                    -- target position (get/set)
		spring.Damper / spring.d                    -- damping ratio (get/set)
		spring.Speed / spring.s                     -- oscillation speed (get/set)
		spring.Clock                                -- clock function (get/set)

	Works with numbers, Vector2, Vector3, or any type supporting +, -, and
	scalar * as long as `clock` returns a number.
]]

local Spring = {}
Spring.__index = Spring

function Spring.new(initial, damper, speed, clock)
	local clockFn = clock or os.clock
	local zero = (initial or 0) * 0

	return setmetatable({
		_clock = clockFn,
		_time0 = clockFn(),
		_position0 = initial or 0,
		_velocity0 = zero,
		_target = initial or 0,
		_damper = damper or 1,
		_speed = speed or 1,
	}, Spring)
end

--- Adds `velocity` to the spring's current velocity.
function Spring:Impulse(velocity)
	self.Velocity += velocity
end

--- Fast-forwards the spring's internal clock by `delta` seconds.
function Spring:TimeSkip(delta)
	local now = self._clock()
	local position, velocity = self:_positionVelocity(now + delta)
	self._position0 = position
	self._velocity0 = velocity
	self._time0 = now
end

function Spring.__index(self, key)
	if Spring[key] then
		return Spring[key]
	end

	if key == "Value" or key == "Position" or key == "p" then
		local position = self:_positionVelocity(self._clock())
		return position
	end

	if key == "Velocity" or key == "v" then
		local _, velocity = self:_positionVelocity(self._clock())
		return velocity
	end

	if key == "Target" or key == "t" then
		return self._target
	end

	if key == "Damper" or key == "d" then
		return self._damper
	end

	if key == "Speed" or key == "s" then
		return self._speed
	end

	if key == "Clock" then
		return self._clock
	end

	error(string.format("%q is not a valid member of Spring", tostring(key)), 2)
end

function Spring.__newindex(self, key, value)
	local now = self._clock()

	if key == "Value" or key == "Position" or key == "p" then
		local _, velocity = self:_positionVelocity(now)
		self._position0 = value
		self._velocity0 = velocity
		self._time0 = now
		return
	end

	if key == "Velocity" or key == "v" then
		local position = self:_positionVelocity(now)
		self._position0 = position
		self._velocity0 = value
		self._time0 = now
		return
	end

	if key == "Target" or key == "t" then
		local position, velocity = self:_positionVelocity(now)
		self._position0 = position
		self._velocity0 = velocity
		self._target = value
		self._time0 = now
		return
	end

	if key == "Damper" or key == "d" then
		local position, velocity = self:_positionVelocity(now)
		self._position0 = position
		self._velocity0 = velocity
		self._damper = value
		self._time0 = now
		return
	end

	if key == "Speed" or key == "s" then
		local position, velocity = self:_positionVelocity(now)
		self._position0 = position
		self._velocity0 = velocity
		self._speed = math.max(value, 0)
		self._time0 = now
		return
	end

	if key == "Clock" then
		local position, velocity = self:_positionVelocity(now)
		self._position0 = position
		self._velocity0 = velocity
		self._clock = value
		self._time0 = value()
		return
	end

	error(string.format("%q is not a valid member of Spring", tostring(key)), 2)
end

--- Solves the damped harmonic oscillator equation at time `now`,
--- returning the resulting position and velocity.
function Spring:_positionVelocity(now)
	local position0 = self._position0
	local velocity0 = self._velocity0
	local target = self._target
	local damper = self._damper
	local speed = self._speed

	local t = speed * (now - self._time0)
	local damperSquared = damper * damper

	local cosCoeff, sinCoeff

	if damperSquared < 1 then
		-- Underdamped: oscillates while decaying.
		local q = math.sqrt(1 - damperSquared)
		local expTerm = math.exp(-damper * t) / q
		cosCoeff = expTerm * math.cos(q * t)
		sinCoeff = expTerm * math.sin(q * t)
	elseif damperSquared == 1 then
		-- Critically damped: fastest return without oscillation.
		local expTerm = math.exp(-damper * t)
		cosCoeff = expTerm
		sinCoeff = expTerm * t
	else
		-- Overdamped: slow, non-oscillating return.
		local q = math.sqrt(damperSquared - 1)
		local term1 = math.exp((-damper + q) * t) / (2 * q)
		local term2 = math.exp((-damper - q) * t) / (2 * q)
		cosCoeff = term1 + term2
		sinCoeff = term1 - term2
	end

	local positionWeight = cosCoeff + damper * sinCoeff

	local position = positionWeight * position0
		+ (1 - positionWeight) * target
		+ (sinCoeff / speed) * velocity0

	local velocity = -speed * sinCoeff * position0
		+ speed * sinCoeff * target
		+ (cosCoeff - damper * sinCoeff) * velocity0

	return position, velocity
end

return Spring
